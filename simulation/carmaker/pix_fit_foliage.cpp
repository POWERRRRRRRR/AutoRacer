// Pool only fitted scan returns. Preserve each visit until geometry agreement
// is established, including distinct returns behind the first surface.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <vector>

namespace {
struct Sample {float s, d, h; uint32_t frame;};
struct Visit {
    float s=0, d=0, h=0;
    uint32_t count=0, frame=0, votes=0;
    void add(const Sample& p) {
        // One vote per sweep. Repeated points on one ray do not create a
        // second observation of the same crown.
        if(frame!=p.frame){frame=p.frame; ++votes;}
        ++count;
        s+=p.s; d+=p.d; h+=p.h;
    }
};
using Pair = std::array<Visit,2>;
using Cells = std::map<uint32_t,Pair>;
constexpr int bands=224;
constexpr int width=120; // 48 m station pages at 40 cm
constexpr float resolution=2.5f;
static_assert(sizeof(Sample)==16);

void scan(const char* name,int source,std::array<Cells,bands>& cells) {
    std::ifstream stream(name,std::ios::binary);
    if(!stream) throw std::runtime_error("required fitted scan stream");
    std::vector<Sample> buf(262144);
    uint64_t total=0, retained=0;
    uint32_t previous=0;
    while(stream) {
        stream.read(reinterpret_cast<char*>(buf.data()),buf.size()*sizeof(Sample));
        if(stream.gcount()%sizeof(Sample)) throw std::runtime_error("incomplete sweep");
        for(size_t k=0;k<stream.gcount()/sizeof(Sample);k++) {
            const auto& q=buf[k];
            if(!std::isfinite(q.s+q.d+q.h)||q.frame<previous||q.frame==0
               ||q.s<0||q.s>10658.1f||std::abs(q.d)>17.01f||q.h>10.21f)
                throw std::runtime_error("invalid fitted sweep");
            previous=q.frame;
            ++total;
            if(q.h<1.25f || std::abs(q.d)<2.f) continue;
            const int s=int(q.s*resolution), d=int((q.d+20.f)*resolution), h=int(q.h*resolution);
            cells.at(s/width)[(s*128+d)*32+h][source].add(q);
            ++retained;
        }
    }
    if(!stream.eof()||!retained) throw std::runtime_error("no usable returns");
    std::cout<<source<<" "<<total<<" "<<retained<<std::endl;
}
}

int main(int argc,char** argv) {
    if(argc!=4) return 1;
    std::array<Cells,bands> cells;
    scan(argv[1],0,cells);
    scan(argv[2],1,cells);
    std::ofstream out(argv[3],std::ios::binary);
    uint64_t n=0;
    for(const auto& band:cells) {
        for(const auto& kv:band) {
            const auto& p=kv.second;
            if(!(p[0].votes && p[1].votes)) continue;
            std::array<float,10> row{};
            for(int i=0;i<2;i++) {
                const auto& a=p[i];
                auto b=row.data()+5*i;
                b[0]=a.s/a.count; b[1]=a.d/a.count; b[2]=a.h/a.count;
                b[3]=float(a.votes); b[4]=float(a.count);
            }
            out.write(reinterpret_cast<const char*>(row.data()),sizeof(row));
            ++n;
        }
    }
    if(!out||!n) throw std::runtime_error("missing joint samples");
    std::cout<<"joint "<<n<<std::endl;
}
