#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

namespace campus {
struct FrameSummary {std::size_t count=0;double mean=0,p95=0,maximum=0;};
struct FrameDistribution {
    std::vector<double>values;
    void add(double ms){if(std::isfinite(ms)&&ms>0)values.push_back(ms);}
    FrameSummary summary()const{
        if(values.empty())return {};
        auto sorted=values;std::sort(sorted.begin(),sorted.end());
        return {sorted.size(),std::accumulate(sorted.begin(),sorted.end(),0.0)/sorted.size(),
            sorted[std::size_t(std::ceil(sorted.size()*.95))-1],sorted.back()};
    }
};
// Optional diagnostics, disabled unless the caller sets SZU_PROFILE_PATH.
// All intervals are raw wall time, not the bounded simulation step.
struct FrameTrace {
    using Clock=std::chrono::steady_clock;
    std::ofstream file;std::filesystem::path destination;std::size_t index=0;
    FrameTrace(){
        std::wstring path;
#ifdef _MSC_VER
        wchar_t*value=nullptr;std::size_t length=0;
        if(_wdupenv_s(&value,&length,L"SZU_PROFILE_PATH")==0&&value)path=value;
        std::free(value);
#elif defined(_WIN32)
        if(const wchar_t*value=_wgetenv(L"SZU_PROFILE_PATH"))path=value;
#else
        if(const char*value=std::getenv("SZU_PROFILE_PATH"))destination=std::filesystem::path(value);
#endif
        if(!path.empty())destination=std::filesystem::path(path);
        if(!destination.empty()){
            file.open(destination);
            if(file)file<<"frame,mode,width,height,raw_ms,update_ms,compose_ms,render_ms,hud_ms,swap_ms,gpu_ms\n";
        }
    }
    static double milliseconds(Clock::time_point a,Clock::time_point b){return std::chrono::duration<double,std::milli>(b-a).count();}
    void metadata(const char*vendor,const char*renderer,const char*version,bool vsync,unsigned refresh){
        if(!file)return;auto path=destination;path+=L".hardware.txt";std::ofstream out(path);
        out<<"vendor="<<vendor<<"\nrenderer="<<renderer<<"\nversion="<<version<<"\nvsync="<<vsync<<"\ndisplay_hz="<<refresh<<'\n';
    }
    void record(int mode,int w,int h,double raw,double update,double compose,double render,double hud,double swap,double gpu=-1){
        if(file){file<<index++<<','<<mode<<','<<w<<','<<h<<','<<raw<<','<<update<<','<<compose<<','<<render<<','<<hud<<','<<swap<<','<<gpu<<'\n';if(index%120==0)file.flush();}
    }
};
}
