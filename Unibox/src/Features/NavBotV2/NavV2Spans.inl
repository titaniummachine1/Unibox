// Connect the facing boundary edges of two triangles. The usable overlap
// belongs to the graph; rendering and the funnel consume its two cross
// sections. One link is produced per triangle pair and action.
auto buildSpan = [&](NavV2Link_t& link)
{
	const Vector origin=link.m_vFrom, delta=link.m_vTo-origin;
	const float distance=std::hypot(delta.x,delta.y);
	if (distance<.01f) return false;
	const Vector side(-delta.y/distance,delta.x/distance,0);
	struct Edge
	{
		Vector a,b;
		float lo,hi;
		Vector at(float s) const { return a+(b-a)*((s-lo)/(hi-lo)); }
	};
	auto facing=[&](uint32_t n,bool source,Edge& result)
	{
		const auto& t=m_vTiles[m_vNodeTile[n]].m_vTris[m_vNodeTri[n]];
		const Vector v[]={t.m_vA,t.m_vB,t.m_vC};
		float best=FLT_MAX;
		for (int i=0;i<3;++i)
		{
			ForEachUncoveredEdgeFragment(n,uint8_t(i),[&](const Vector& fa,const Vector& fb)
			{
				Edge e{fa,fb};
				e.lo=(e.a-origin).Dot(side); e.hi=(e.b-origin).Dot(side);
				if (e.lo>e.hi) { std::swap(e.lo,e.hi); std::swap(e.a,e.b); }
				if (e.hi-e.lo<.5f || e.lo>.1f || e.hi<-.1f) return;
				if (((e.b-e.a).Cross(v[(i+2)%3]-e.a).z>0.f)!=source) return;
				const float d=(e.at(0.f)-(source?origin:link.m_vTo)).Length();
				if (d<best) { best=d; result=e; }
			});
		}
		return best<48.f;
	};
	Edge from{},to{};
	if (!facing(link.m_uFrom,true,from) || !facing(link.m_uTo,false,to)) return false;
	const float lo=std::max(from.lo,to.lo), hi=std::min(from.hi,to.hi);
	if (hi-lo<1.f) return false;
	const auto area=[&](uint32_t n) { return m_vTiles[m_vNodeTile[n]].m_vTris[m_vNodeTri[n]].m_iArea; };
	const float height=area(link.m_uFrom)==kNavV2AreaCrouch || area(link.m_uTo)==kNavV2AreaCrouch ? 62.f : 82.f;
	// Points lie on the Recast boundary edges themselves, so the span endpoints
	// always touch the rendered surface. Walking steps are baked into Recast;
	// only jumps, duck-jumps and drops remain here.
	// Jump height is a step height: any rise above the walkable step up to the
	// 72 hu jump reach is a legal transition. The whole 48 hu hull width must
	// fit: the surfaces +/-24 hu left and right of the crossing may differ by at
	// most 72 hu. No ballistic arc simulation.
	const float halfWidth=TFGame::HULL_HALF_WIDTH;
	auto classify=[&](float s)->int
	{
		if (s<lo+halfWidth || s>hi-halfWidth) return 0;
		const Vector a=from.at(s), b=to.at(s);
		const float gap=a.DistTo2D(b);
		const float stepLimit=m_flStepHeight+kCellHeight;
		const float riseC=b.z-a.z;
		const float riseL=to.at(s-halfWidth).z-from.at(s-halfWidth).z;
		const float riseR=to.at(s+halfWidth).z-from.at(s+halfWidth).z;
		const float maxRise=std::max({riseC,riseL,riseR});
		const float minRise=std::min({riseC,riseL,riseR});
		if ((b.x-a.x)*delta.x+(b.y-a.y)*delta.y<0.f || gap>distance+48.f || minRise<-kMaxDrop) return 0;
		if (maxRise>TFGame::CROUCH_JUMP_REACH+.01f) return 0;
		if (minRise<-stepLimit)
		{
			if (maxRise>stepLimit) return 0;
			const float flReach=kLinkRunSpeed*std::sqrt(2.f*std::max(0.f,-riseC)/TFGame::GRAVITY)+48.f;
			if (gap>flReach) return 0;
			const Vector q(b.x,b.y,a.z);
			if (hitsPane(a,q) || hitsPane(q,b)) return 0;
			return NavV2TraceClear(a,q,height) && NavV2TraceClear(q,b,height) ? kNavV2LinkDrop : 0;
		}
		if (maxRise<=stepLimit) return 0;
		const bool duck=maxRise>TFGame::JUMP_APEX;
		const float flHull=duck ? 62.f : height;
		if (hitsPane(a,b) || !NavV2TraceClear(a,a,height) || !NavV2TraceClear(b,b,flHull)) return 0;
		// Jump as a step-up: lift the hull at the source to the higher surface,
		// sweep horizontally at that height, then drop onto the target. Checks
		// fences/walls/overhangs between the two edges, not just the endpoints.
		const float flHigh=std::max(a.z,b.z);
		const Vector aLift(a.x,a.y,flHigh);
		const Vector bHigh(b.x,b.y,flHigh);
		if (flHigh>a.z+.01f && !NavV2TraceClear(a,aLift,flHull)) return 0;
		if (!NavV2TraceClear(aLift,bHigh,flHull)) return 0;
		if (b.z<flHigh-.01f && !NavV2TraceClear(bHigh,b,flHull)) return 0;
		return duck ? kNavV2LinkDuckJump : kNavV2LinkJump;
	};
	// Pick the first clear run along the shared edge overlap, then widen it.
	// The midpoint succeeds for almost every edge; extra probes only matter
	// when an obstacle interrupts part of the edge.
	float seed=0.f;
	int kind=0;
	for (int i=0;i<5 && !kind;++i)
	{
		seed=std::lerp(lo,hi,(float(i)+.5f)/5.f);
		kind=classify(seed);
	}
	if (!kind) return false;
	auto extend=[&](float end)->float
	{
		const int count=std::max(1,int(std::ceil(std::fabs(end-seed)/16.f)));
		float good=seed;
		for (int i=1;i<=count;++i)
		{
			const float test=std::lerp(seed,end,float(i)/count);
			if (classify(test)!=kind)
			{
				float x=good,y=test;
				for (int j=0;j<3;++j)
				{
					const float m=(x+y)*.5f;
					if (classify(m)==kind) x=m; else y=m;
				}
				return x;
			}
			good=test;
		}
		return good;
	};
	const float left=extend(hi), right=extend(lo), mid=(left+right)*.5f;
	if (left-right<1.f) return false;
	link.m_iType=uint8_t(kind);
	link.m_vFrom=from.at(mid); link.m_vTo=to.at(mid);
	link.fromHalf=(from.at(left)-from.at(right))*.5f;
	link.toHalf=(to.at(left)-to.at(right))*.5f;
	return true;
};
