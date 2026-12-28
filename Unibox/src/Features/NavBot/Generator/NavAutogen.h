#pragma once
#include "NavGenerator.h"

class CNavFile;

namespace NavAutogen
{
	std::string FilePath(const std::string& sLevel);
	unsigned MapSize(const std::string& sLevel);
	bool IsCurrent(const CNavFile& tFile, unsigned uBspSize);
	bool Convert(const std::vector<NavGen::Area>& vAreas, unsigned uBspSize, CNavFile& tFile);
	bool Start(const std::string& sLevel);
	bool TakeResult(); // Main thread only; saves a completed mesh before returning true.
	bool IsPending(); // Includes completed results not yet consumed.
	void Cancel(bool bForgetFailure = true);
}
