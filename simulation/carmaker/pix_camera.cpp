// Offline image-based rendering of measured, fixed geometry. No pose or control outputs.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {
struct V {
    float x,y,z;
    V operator+(V r) const { return {x+r.x,y+r.y,z+r.z}; }
    V operator-(V r) const { return {x-r.x,y-r.y,z-r.z}; }
    V operator*(float s) const { return {x*s,y*s,z*s}; }
    float dot(V r) const { return x*r.x+y*r.y+z*r.z; }
};
struct View {
    V center, right, down, forward;
    float f,cx,cy,k1,k2;
    explicit View(const float* v):center{v[0],v[1],v[2]},right{v[3],v[4],v[5]},
        down{v[6],v[7],v[8]},forward{v[9],v[10],v[11]},
        f(v[12]),cx(v[13]),cy(v[14]),k1(v[15]),k2(v[16]) {}
    V to_local(V p) const { auto a=p-center;return {a.dot(right),a.dot(down),a.dot(forward)}; }
    // Inverse of the division lens model at the measured ray angle.
    bool project(V p,float &u,float &v) const {
        if(p.z<.65f||p.z>90.f||std::abs(p.x)>1.48f*p.z||std::abs(p.y)>1.16f*p.z) return false;
        const float x=p.x/p.z,y=p.y/p.z;
        float r=x*x+y*y;
        if(r>4.f) return false;
        float scale=1;
        for(int i=0;i<3;i++){
            const float b=r*scale*scale;
            scale-=(scale-1-b*(k1+k2*b))/std::max(.15f,1-2*r*scale*(k1+2*k2*b));
        }
        u=cx+f*scale*x;v=cy+f*scale*y;
        return u>=1&&u<510&&v>=1&&v<382;
    }
};
constexpr int SW=256, SH=192;
inline float edge(float x) {return std::min(1.f,x*.045f);}
void stamp(float* depth,int w,int h,float x,float y,float z,float rad) {
    const int l=std::max(0,int(std::ceil(x-rad))),r=std::min(w-1,int(std::floor(x+rad)));
    const int t=std::max(0,int(std::ceil(y-rad))),b=std::min(h-1,int(std::floor(y+rad)));
    for(int j=t;j<=b;j++)for(int i=l;i<=r;i++){
        if((j-y)*(j-y)+(i-x)*(i-x)>rad*rad)continue;
        float& d=depth[j*w+i];
        if(z<d)d=z;
    }
}
void rasterize(V p,V a,V b,float* depth,int w,int h,const View& v,
               float* uv,V up,V ua,V ub) {
    auto screen=[&](V u){return V{v.cx+v.f*u.x/u.z,v.cy+v.f*u.y/u.z,1/u.z};};
    p=screen(p);a=screen(a);b=screen(b);
    const int l=std::max(0,int(std::ceil(std::min({p.x,a.x,b.x}))));
    const int r=std::min(w-1,int(std::floor(std::max({p.x,a.x,b.x}))));
    const int t=std::max(0,int(std::ceil(std::min({p.y,a.y,b.y}))));
    const int end=std::min(h-1,int(std::floor(std::max({p.y,a.y,b.y}))));
    if(uv){up=up*p.z;ua=ua*a.z-up;ub=ub*b.z-up;}
    a=a-p;b=b-p;
    const float det=a.x*b.y-b.x*a.y;
    if(std::abs(det)<1.e-5f)return;
    for(int j=t;j<=end;j++)for(int i=l;i<=r;i++){
        const float u=((i-p.x)*b.y-(j-p.y)*b.x)/det;
        const float s=(a.x*(j-p.y)-a.y*(i-p.x))/det;
        if(u<0||s<0||s+u>1)continue;
        float z=1/(p.z+u*a.z+s*b.z);
        if(z>.65f && z<50 && z<depth[j*w+i]){
            depth[j*w+i]=z;
            if(uv){
                V st=(up+ua*u+ub*s)*z;
                uv[2*(j*w+i)]=st.x;
                uv[2*(j*w+i)+1]=st.y;
            }
        }
    }
}
void triangle(V p,V a,V b,float* depth,int w,int h,const View& v,
              float* uv=nullptr,V up={},V ua={},V ub={}) {
    // A side-looking camera can straddle a complete road section. Clip in
    // camera space so both depth and texture coordinates survive projection.
    constexpr float near_z=.3f;
    if(std::min({p.z,a.z,b.z})>=near_z)
        return rasterize(p,a,b,depth,w,h,v,uv,up,ua,ub);
    if(std::max({p.z,a.z,b.z})<near_z)return;
    struct Vertex {V pos,tex;};
    Vertex last{b,ub}, clipped[4];
    int n=0;
    for(Vertex next : {Vertex{p,up},Vertex{a,ua},Vertex{b,ub}}){
        const bool inside=next.pos.z>=near_z;
        if(inside!=(last.pos.z>=near_z)){
            const float t=(near_z-last.pos.z)/(next.pos.z-last.pos.z);
            clipped[n++]={last.pos+(next.pos-last.pos)*t,last.tex+(next.tex-last.tex)*t};
        }
        if(inside)clipped[n++]=next;
        last=next;
    }
    for(int i=2;i<n;i++)
        rasterize(clipped[0].pos,clipped[i-1].pos,clipped[i].pos,depth,w,h,v,uv,
                  clipped[0].tex,clipped[i-1].tex,clipped[i].tex);
}
// Perspective-correct road coordinates. Keep the UV calculation out of the sensor ABI.
extern "C" void coordinates(int w,int h,const float* target,const float* road,int sections,
                            float* depth,float* uv){
    const View v(target);
    std::fill(depth,depth+w*h,100.f);
    std::fill(uv,uv+2*w*h,-1.f);
    for(int i=1;i<sections;i++){
        auto corner=[&](int j){auto p=road+3*j;return v.to_local({p[0],p[1],p[2]});};
        V a=corner(2*i-2),b=corner(2*i-1),c=corner(2*i),d=corner(2*i+1);
        const float t=float(i);
        triangle(a,b,c,depth,w,h,v,uv,{0,t-1,0},{1,t-1,0},{0,t,0});
        triangle(c,d,b,depth,w,h,v,uv,{0,t,0},{1,t,0},{1,t-1,0});
    }
}
V rgb(const uint8_t* image,float x,float y){
    const int i=int(x),j=int(y);
    auto at=[&](int k,int l){const auto q=image+(l*512+k)*3;return V{float(q[0]),float(q[1]),float(q[2])};};
    float u=x-i,v=y-j;
    return (at(i,j)*(1-u)+at(i+1,j)*u)*(1-v)+(at(i,j+1)*(1-u)+at(i+1,j+1)*u)*v;
}
}
// src index 0 = no observation, 1..n identify real source frames in the returned ledger.
extern "C" void render(int w,int h,const float* target,const float* points,int count,
                       const float* road,int sections,const float* source,int n,
                       const uint8_t* const* images,uint8_t* pixels,float* depth,uint8_t* src,uint8_t* sky){
    const View v(target);
    std::fill(depth,depth+w*h,100.f);
    std::fill(src,src+w*h,0);
    std::fill(pixels,pixels+w*h*3,0);
    // Road triangles are analytic surfaces, and take precedence over noisy ground returns.
    for(int i=1;i<sections;i++){
        auto corner=[&](int j){auto p=road+3*j;return v.to_local({p[0],p[1],p[2]});};
        V a=corner(2*i-2),b=corner(2*i-1),c=corner(2*i),d=corner(2*i+1);
        triangle(a,b,c,depth,w,h,v);triangle(c,d,b,depth,w,h,v);
    }
    std::vector<float> surfels(w*h,100.f);
    std::vector<View> cams;
    std::vector<float> occlusion(SW*SH*n,100.f);
    for(int j=0;j<n;j++)cams.emplace_back(source+j*17);
    for(int i=0;i<count;i++){
        V p{points[4*i],points[4*i+1],points[4*i+2]};
        V q=v.to_local(p);
        if(q.z>=.65f&&q.z<=50.f){
            float x=v.cx+v.f*q.x/q.z,y=v.cy+v.f*q.y/q.z;
            if(x>=-24 && x<w+24 && y>=-24 && y<h+24){
                float rad=std::clamp(.165f*v.f/q.z,.95f,24.f);
                stamp(surfels.data(),w,h,x,y,q.z,rad);
            }
        }
        // A source can be occluded by objects outside the target frustum.
        for(int j=0;j<n;j++){
            V a=cams[j].to_local(p);
            float u,r;
            if(cams[j].project(a,u,r))
                stamp(&occlusion[j*SW*SH],SW,SH,.5f*u,.5f*r,a.z,std::clamp(10.f/a.z,1.f,6.f));
        }
    }
    for(int j=0;j<h;j++)for(int i=0;i<w;i++){
        int l=j*w+i;float z=depth[l];
        if(surfels[l]<z-std::max(.4f,.065f*z))z=surfels[l];
        // Unsupported distance approximation goes only to a separate preview layer.
        const bool far=z>=50;
        if(far&&!sky){depth[l]=0;continue;}
        depth[l]=far?0:z;
        V dir=v.forward+v.right*((i-v.cx)/v.f)+v.down*((j-v.cy)/v.f);
        V hit=v.center+dir*(far?48.f:z);
        float ray2=dir.dot(dir);
        float sum=0,top=0;V color{0,0,0};
        for(int k=0;k<n;k++){
            const auto &cam=cams[k];
            V q=cam.to_local(hit);
            float u,r;
            if(!cam.project(q,u,r))continue;
            const float near=occlusion[k*SW*SH+int(r*.5f)*SW+int(u*.5f)];
            if(!far&&q.z>near+std::max(.55f,.09f*q.z))continue;
            if(far&&near<8.f)continue;
            V beam=hit-cam.center;
            float norm=beam.dot(beam);
            float cosine=beam.dot(dir)/std::sqrt(norm*ray2);
            // Road paint is a surface. Opposing passes can see it from either direction.
            if(cosine<.2f && z==surfels[l])continue;
            float fade=edge(std::min({u,r,511-u,383-r}));
            V diff=v.center-cam.center;
            float val=fade/((1+.12f*diff.dot(diff))*(1+12*(1-cosine))*(1+.001f*norm));
            val*=val;
            if(val<top*.02f)continue;
            if(val>top){if(!far)src[l]=k+1;top=val;}
            color=color+rgb(images[k],u,r)*val;
            sum+=val;
        }
        if(sum>0){
            color=color*(1/sum);
            uint8_t* dest=far?sky:pixels;
            dest[3*l]=uint8_t(std::clamp(color.x+.5f,0.f,255.f));
            dest[3*l+1]=uint8_t(std::clamp(color.y+.5f,0.f,255.f));
            dest[3*l+2]=uint8_t(std::clamp(color.z+.5f,0.f,255.f));
        }
    }
}

// Test the ribbon against above-road surfaces only. Ground samples with a finite
// footprint otherwise shadow the road behind them in grazing-angle views.
extern "C" void elevated(int w,int h,const float* target,const float* anchors,int n,float* depth){
    const View v(target);
    std::fill(depth,depth+w*h,100.f);
    for(int i=0;i<n;i++){
        const float* p=anchors+12*i;
        if(p[8]<.24f && std::abs(p[11])<5.f)continue;
        V q=v.to_local({p[0],p[1],p[2]});
        if(q.z<.7f||q.z>50.f)continue;
        float x=v.cx+v.f*q.x/q.z,y=v.cy+v.f*q.y/q.z;
        if(x< -26||x>w+26||y< -26||y>h+26)continue;
        stamp(depth,w,h,x,y,q.z,std::clamp(1.56f*p[6]*v.f/q.z,.9f,26.f));
    }
}
