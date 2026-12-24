// Histogram-free local range modes for a world-space surface strip.
// Visits in the two directions stay independent through depth selection.
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <algorithm>
#include <vector>
#include <iostream>
#include <array>
#include <cstdint>
#include <string>
namespace {
constexpr int H=81;
struct Sample { float s,lat,h; unsigned id; };
struct Mode {
    float depth=0,m2=0;
    unsigned count=0,frame=0,votes=0;
    void add(float x,unsigned id){
        if(frame!=id){frame=id;++votes;}
        float delta=x-depth;
        depth+=delta/++count;
        m2+=delta*(x-depth);
    }
    float reliability() const {
        if(votes<2)return 0.f;
        return std::sqrt(float(count))*std::min(1.f,votes*.25f)/(1.f+120.f*m2/count);
    }
};
struct Pair {
    Mode a,b;
    void add(float x,unsigned id){
        if(!a.count || std::abs(x-a.depth)<.24f){a.add(x,id);return;}
        if(!b.count || std::abs(x-b.depth)<.24f){b.add(x,id);return;}
        if(a.count==1 && b.count>1){a=Mode{};a.add(x,id);}
        else if(b.count==1){b=Mode{};b.add(x,id);}
    }
};
struct Estimate{float depth=0,weight=0;};

// The two passes have independent scan counters. One vote per distinct
// scan per mode keeps the number of returns in a beam from controlling
// the result. Retain competing surfaces until neighbourhood selection.
struct Peak {
    float range=0,scatter=0;
    unsigned last=0;
    std::uint16_t up=0,down=0;
    int votes() const{return int(up)+int(down);}
    void vote(float distance,unsigned scan,bool reverse){
        if(scan==last)return;
        last=scan;
        auto& count=reverse?down:up;
        if(count==65535)return;
        ++count;
        const float delta=distance-range;
        range+=delta/votes();
        scatter+=delta*(distance-range);
    }
    float support() const {
        if(votes()<2)return 0.f;
        float both=std::min(up,down);
        return (std::sqrt(float(votes()))+.9f*std::sqrt(both))/(1.f+45.f*scatter/votes());
    }
};
struct Candidates{
    std::array<Peak,6> modes{};
    void add(float distance,unsigned scan,bool reverse){
        int best=-1,weak=-1;
        float limit=.19f;
        for(int k=0;k<6;++k){
            const Peak& p=modes[k];
            if(!p.votes()){weak=k;break;}
            float d=std::abs(p.range-distance);
            if(d<limit){best=k;limit=d;}
            if(p.votes()==1 && (weak<0||p.last<modes[weak].last))weak=k;
        }
        if(best<0){
            if(weak<0)return;
            modes[weak]=Peak{};
            best=weak;
        }
        modes[best].vote(distance,scan,reverse);
    }
};
void collect_modes(int w,const std::string& root,const std::string& output){
    std::vector<Candidates> peaks(2*w*H);
    std::vector<Sample> buf(262144);
    for(int reverse=0;reverse<2;reverse++){
        // Explicit train-only paths. No reference observations are opened.
        std::ifstream src(root+(reverse?"/down.train":"/up.train"),std::ios::binary);
        uint64_t seen=0;
        unsigned previous=0;
        while(src){
            src.read((char*)buf.data(),sizeof(Sample)*buf.size());
            if(src.gcount()%sizeof(Sample))throw std::runtime_error("truncated train sample");
            for(size_t j=0;j<src.gcount()/sizeof(Sample);++j){
                const auto& p=buf[j];
                if(!std::isfinite(p.s+p.lat+p.h)||p.s<0||p.s>11500||std::abs(p.lat)>17.1f||
                   std::abs(p.h)>12||!p.id||p.id<previous||p.id>=0x80000000u)
                    throw std::runtime_error("invalid train sample");
                previous=p.id;
                const int x=int(p.s*8+.5f), y=int((p.h+1)*8+.5f);
                if(x<0||x>=w||y<0||y>=H)continue;
                unsigned id=p.id|(reverse?0x80000000u:0u);
                peaks[((p.lat<0)*w+x)*H+y].add(std::abs(p.lat),id,reverse);
                ++seen;
            }
        }
        if(!src.eof()||!seen)throw std::runtime_error("empty train survey");
        std::cout<<"train "<<reverse<<" "<<seen<<std::endl;
    }
    std::ofstream out(output,std::ios::binary);
    for(auto& cell:peaks){
        std::array<Estimate,6> v{};
        int n=0;
        for(auto& p:cell.modes){
            float q=p.support();
            if(q>0)v[n++]={p.range,q};
        }
        for(int i=0;i<4;++i){
            for(int j=i+1;j<n;++j)if(v[j].weight>v[i].weight)std::swap(v[i],v[j]);
        }
        out.write((const char*)v.data(),4*sizeof(Estimate));
    }
    out.close();
    if(!out)throw std::runtime_error("writing multiple depths");
}

// For each mode look for a locally continuous surface, irrespective of
// its rank in adjacent cells. Do not connect a wall through the foliage
// in front of it. Capture directions have already contributed their votes.
using Cell=std::array<Estimate,4>;
std::array<Estimate,2> select_surfaces(const Cell* grid,int x,int y,int w){
    const auto& cell=grid[x*H+y];
    struct Candidate{float z,q,score;};
    std::array<Candidate,4> valid{};
    int n=0;
    for(auto m:cell){
        if(!m.weight)break;
        float total=0,numerator=0;
        int count=0;
        bool horizontal=false,vertical=false;
        for(int a=std::max(0,x-1);a<=std::min(w-1,x+1);++a)
        for(int b=std::max(0,y-1);b<=std::min(H-1,y+1);++b){
            if(a==x && b==y)continue;
            float weight=0,shift=0;
            for(auto p:grid[a*H+b]){
                if(!p.weight)break;
                float delta=p.depth-m.depth;
                if(std::abs(delta)>.235f)continue;
                float s=std::min(1.f,.5f*p.weight)/(1.f+75.f*delta*delta);
                if(s>weight){weight=s;shift=delta;}
            }
            if(weight>0){
                ++count;total+=weight;numerator+=shift*weight;
                horizontal|=a!=x;
                vertical|=b!=y;
            }
        }
        if(count<3||total<.8f||!horizontal||!vertical)continue;
        float z=m.depth+numerator/(total+std::max(1.8f,m.weight));
        float confidence=std::min(1.f,.13f+.29f*m.weight)*std::min(1.f,.2f+.20f*total);
        valid[n++]={z,confidence,m.weight*(.65f+total)};
    }
    std::array<Estimate,2> result{};
    if(!n)return result;
    int primary=0;
    for(int k=1;k<n;++k)if(valid[k].score>valid[primary].score)primary=k;
    int near=primary;
    for(int k=0;k<n;++k){
        if(valid[k].z<valid[near].z-.40f && valid[k].score>=.27f*valid[primary].score &&
           valid[k].q>=.32f)near=k;
    }
    int far=-1;
    for(int k=0;k<n;++k){
        if(valid[k].z>=valid[near].z+.40f && valid[k].q>=.27f &&
           (far<0||valid[k].score>valid[far].score))far=k;
    }
    result[0]={valid[near].z,valid[near].q};
    if(far>=0)result[1]={valid[far].z,valid[far].q};
    return result;
}
void resolve(int w,const std::string& input,const std::string& output){
    std::vector<Cell> grid(w*H);
    std::ifstream src(input,std::ios::binary);
    std::ofstream dst(output,std::ios::binary);
    for(int side=0;side<2;++side){
        if(!src.read((char*)grid.data(),grid.size()*sizeof(Cell)))
            throw std::runtime_error("truncated mode grid");
        std::array<unsigned,2> count{};
        for(int x=0;x<w;++x)for(int y=0;y<H;++y){
            auto q=select_surfaces(grid.data(),x,y,w);
            dst.write((char*)q.data(),sizeof(q));
            for(int j=0;j<2;++j)count[j]+=q[j].weight>0;
        }
        std::cout<<"side "<<side<<" "<<count[0]<<" "<<count[1]<<std::endl;
    }
    dst.close();
    if(src.peek()!=EOF||!dst)throw std::runtime_error("invalid mode grid");
}
}
int main(int argc,char** argv) {
    if(argc!=5)throw std::runtime_error("need direction file, output, length and mode");
    const int w=std::stoi(argv[3]);
    if(w<1 || w>90000)throw std::runtime_error("sheet length");
    if(std::string(argv[4])=="modes"){
        collect_modes(w,argv[1],argv[2]);
        return 0;
    }
    if(std::string(argv[4])=="resolve"){
        resolve(w,argv[1],argv[2]);
        return 0;
    }
    bool held=std::stoi(argv[4])!=0;
    std::vector<Pair> grid(2*w*H);
    std::ifstream src(argv[1],std::ios::binary);
    std::ofstream out(argv[2],std::ios::binary);
    std::vector<Sample> raw(262144);
    uint64_t count=0;
    while(src){
        src.read((char*)raw.data(),sizeof(Sample)*raw.size());
        if(src.gcount()%sizeof(Sample))throw std::runtime_error("bad scan sample");
        for(size_t j=0;j<src.gcount()/sizeof(Sample);++j){
            const auto& p=raw[j];
            if(!std::isfinite(p.s+p.lat+p.h))throw std::runtime_error("nonfinite observation");
            int x=std::lround(p.s*8),y=std::lround((p.h+1)*8);
            if(x<0 || x>=w || y<0 || y>=H)continue;
            grid[((p.lat<0)*w+x)*H+y].add(std::abs(p.lat),p.id);
            count++;
        }
    }
    if(!src.eof() || !count)throw std::runtime_error("missing points");
    unsigned yes=0;
    for(const auto& q:grid){
        auto v=held?(q.a.count>=q.b.count?q.a:q.b):
            (q.a.reliability()>=q.b.reliability()?q.a:q.b);
        float w=held?v.count:v.reliability();
        Estimate e=w>0?Estimate{v.depth,w}:Estimate{};
        if(w>0)yes++;
        out.write((const char*)&e,sizeof(e));
    }
    if(!out)throw std::runtime_error("writing grid");
    std::cout<<count<<" "<<yes<<std::endl;
}
