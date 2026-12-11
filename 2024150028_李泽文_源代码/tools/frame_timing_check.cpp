#include "frame_timing.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
int main(){campus::FrameDistribution samples;
 for(int i=0;i<99;++i)samples.add(16.0);samples.add(120.0);
 auto s=samples.summary();assert(s.count==100);assert(std::abs(s.mean-17.04)<1e-6);assert(s.p95==16);assert(s.maximum==120);
 samples.add(0);samples.add(-1);assert(samples.summary().count==100);
 std::cout<<"Raw frame spikes retained; mean/P95/max and invalid samples verified.\n";
}
