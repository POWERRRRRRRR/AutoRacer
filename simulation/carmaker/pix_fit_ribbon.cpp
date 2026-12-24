// Extract observations in continuous survey coordinates from registered,
// deskewed laser scans. Keep validation frames completely out of fitting.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
constexpr int N = 42663;
struct Section { double s,x,y,z,tx,ty,bank,grade,left,right; };
struct Hit { float x,y,z,intensity; };
struct Sample { float station,lateral,height; unsigned frame; };
static_assert(sizeof(Section)==80 && sizeof(Hit)==16 && sizeof(Sample)==16);
void require(bool ok) { if(!ok) throw std::runtime_error("invalid survey stream"); }
}
int main(int argc,char** argv) {
    require(argc==4);
    const std::string prefix=argv[1];
    std::ifstream src(prefix+".f32",std::ios::binary), meta(prefix+".frames");
    std::ifstream axis(argv[2],std::ios::binary);
    std::vector<Section> sections(N);
    require(axis.read((char*)sections.data(),N*sizeof(Section)) && axis.peek()==EOF);
    for(int i=1;i<N;i++)require(sections[i].s>sections[i-1].s);
    std::ofstream train(std::string(argv[3])+".train",std::ios::binary),test(std::string(argv[3])+".held",std::ios::binary);
    int start,n,held;
    double dx,dy,dz,x0,y0,z0;
    uint64_t total=0,counts[2]={};
    unsigned id=0;
    std::vector<Hit> points;
    while(meta>>start>>n>>held>>dx>>dy>>dz>>x0>>y0>>z0) {
        require(start>=0 && start<N && n>0 && n<=180000 && (held==0||held==1));
        points.resize(n);
        require(bool(src.read((char*)points.data(),n*sizeof(Hit))));
        ++id; total+=n;
        auto& stream=held ? test : train;
        int k=start;
        for(int j=0;j<n;j++) {
            if(held && j%5)continue;
            const auto p=points[j];
            double x=p.x+dx,y=p.y+dy,z=p.z+dz;
            if(!std::isfinite(x+y+z) || std::abs(z-z0)>13 ||
               (x-x0)*(x-x0)+(y-y0)*(y-y0)>23.*23.)continue;
            const int begin=std::max(0,start-116),end=std::min(N-1,start+116);
            auto distance=[&](int i){auto& a=sections[i];return (a.x-x)*(a.x-x)+(a.y-y)*(a.y-y);};
            double d=distance(k);
            // A local search alone can jump between the legs of a hairpin.
            for(int i=begin;i<=end;i+=16){
                auto v=distance(i);
                if(v<d){d=v;k=i;}
            }
            int prev=k;
            for(int i=std::max(begin,prev-12);i<=std::min(end,prev+12);i++){
                auto v=distance(i);
                if(v<d){d=v;k=i;}
            }
            const auto& a=sections[k];
            double u=(x-a.x)*a.tx+(y-a.y)*a.ty,v=(y-a.y)*a.tx-(x-a.x)*a.ty;
            double h=z-a.z-a.grade*u;
            double s=a.s+u;
            if(std::abs(u)>.42 || s<0 || s>sections.back().s ||
               std::abs(v)>17 || std::abs(v)<.85 || h<-.9 || h>10.2)continue;
            const double edge=v>0?a.left:a.right;
            if(std::abs(v)<edge-1.15 || h-a.bank*v<.075)continue;
            Sample r={float(s),float(v),float(h),id};
            stream.write((const char*)&r,sizeof(r));counts[held]++;
        }
        if(id%1200==0)std::cout<<id<<" "<<total<<" "<<counts[0]<<" "<<counts[1]<<std::endl;
    }
    require(meta.eof() && src.peek()==EOF && train && test && counts[0] && counts[1]);
    std::cout<<"complete "<<id<<" "<<total<<" "<<counts[0]<<" "<<counts[1]<<std::endl;
}
