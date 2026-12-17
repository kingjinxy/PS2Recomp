// GS backend that draws on the RSX. Enabled by the file USRDIR/rsx; see gs_rsx_backend.cpp.
#pragma once
#include "runtime/gs/gs_backend.h"
#include <memory>
struct GSRegisters;
// nullptr unless RSX rendering is enabled.
std::unique_ptr<GSRasterBackend> ps3MakeRsxBackend(const GSRegisters *regs);
