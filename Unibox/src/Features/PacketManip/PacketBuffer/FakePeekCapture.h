#pragma once

class CTFPlayer;
struct MoveStorage;

// Indexed by the input sequence, not CUserCmd::command_number.
void FakePeekCaptureBeforePrediction(CTFPlayer* pLocal, int iSequence);
bool FakePeekGetCapture(int iSequence, MoveStorage& tMove);
