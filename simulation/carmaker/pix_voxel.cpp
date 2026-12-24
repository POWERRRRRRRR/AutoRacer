// Bounded local projection (accounting for stacked switchbacks) and repeated-return voxels.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

struct Point {float x,y,z,i;};
struct Cell {
    // Average at most one return from each scan, so a stopped scan cannot fill a voxel alone.
    double x=0,y=0,z=0,i=0;
    int last=-1,n=0;
    unsigned mask=0;
    void add(Point p,int frame,int run) {
        if(last==frame) return;
        last=frame; ++n; mask |= 1u<<run;
        x+=p.x; y+=p.y; z+=p.z; i+=p.i;
    }
};
struct Reference {double x,y,z,tx,ty;};
struct Ground {int index; float lateral,z,along;};
static_assert(sizeof(Point)==16 && sizeof(Ground)==16);
using Key=uint64_t;

Key voxel(Point p){
    auto ix=[](float x) {return Key(int(std::floor(x/.16))+50000);};
    return (ix(p.x)<<40)|(ix(p.y)<<20)|ix(p.z);
}
int main(){
    std::vector<Reference> road;
    Reference r;
    std::ifstream ref("axis.txt");
    while(ref>>r.x>>r.y>>r.z>>r.tx>>r.ty)road.push_back(r);
    if(road.size()!=42663)throw std::runtime_error("road samples");
    std::unordered_map<Key, Cell> cloud;
    cloud.reserve(18000000);
    int frame=0;
    for(int run=0;run<2;run++){
        const char *base=run?"downhill":"uphill";
        std::ifstream in(std::string(base)+".f32",std::ios::binary);
        std::ifstream list(std::string(base)+".frames");
        std::ofstream samples[2];
        samples[0].open(std::string(base)+".ground",std::ios::binary);
        samples[1].open(std::string(base)+".validation",std::ios::binary);
        int idx,n,hold;
        double dx,dy,dz,cx,cy,cz;
        std::vector<Point> buffer;
        while(list>>idx>>n>>hold>>dx>>dy>>dz>>cx>>cy>>cz) {
            if(idx<0||idx>=int(road.size())||hold<0||hold>1||n<=0||n>180000)
                throw std::runtime_error("invalid frame");
            ++frame;
            buffer.resize(n);
            if(!in.read((char*)buffer.data(),n*sizeof(Point)))throw std::runtime_error("short input");
            for(int j=0;j<n;++j){
                Point p=buffer[j];
                p.x+=dx; p.y+=dy; p.z+=dz;
                if(!hold)cloud[voxel(p)].add(p,frame,run);
                // Thin only after individual timestamps and orientations have been applied.
                if(j%5 || p.z>cz-.25 || p.z<cz-4.5 ||
                   (p.x-cx)*(p.x-cx)+(p.y-cy)*(p.y-cy)>225.)continue;
                int nearest=-1;
                double best=27;
                auto query=[&](int i){
                    auto &a=road[i];
                    double x=p.x-a.x,y=p.y-a.y,z=p.z-a.z;
                    double d=x*x+y*y+.12*z*z;
                    if(d<best){best=d;nearest=i;}
                };
                for(int k=std::max(0,idx-92);k<std::min(int(road.size()),idx+93);k+=10)query(k);
                if(nearest<0)continue;
                int m=nearest;
                for(int k=std::max(0,m-6);k<std::min(int(road.size()),m+7);k++)query(k);
                auto &a=road[nearest];
                double x=p.x-a.x,y=p.y-a.y;
                double lat=y*a.tx-x*a.ty, along=x*a.tx+y*a.ty;
                if(std::abs(lat)>3.5||std::abs(along)>.26||std::abs(p.z-a.z)>2.5)continue;
                Ground rec{nearest,float(lat),p.z,float(along)};
                samples[hold].write((char*)&rec,sizeof(rec));
            }
            if(frame%500==0) {std::printf("%d frames, %zu voxels\n",frame,cloud.size());std::fflush(stdout);}
            if(cloud.size()>75000000)throw std::runtime_error("voxel budget exceeded");
        }
        if(!in.eof() && in.peek()!=EOF)throw std::runtime_error("frame count");
        for(auto &stream:samples)if(!stream.flush())throw std::runtime_error("ground write error");
    }
    std::ofstream pc("registered.f32",std::ios::binary),hits("support.bin",std::ios::binary);
    size_t count=0,common=0;
    for(auto &item:cloud) {
        auto &c=item.second;
        if(c.n<2)continue;
        Point p{float(c.x/c.n),float(c.y/c.n),float(c.z/c.n),float(c.i/c.n)};
        uint16_t h=(std::min(c.n,16383)<<2)|c.mask;
        pc.write((char*)&p,sizeof(p));
        hits.write((char*)&h,sizeof(h));
        count++;common+=c.mask==3;
    }
    if(!pc.flush()||!hits.flush())throw std::runtime_error("point write error");
    std::printf("%zu stable, %zu both directions\n",count,common);
}
