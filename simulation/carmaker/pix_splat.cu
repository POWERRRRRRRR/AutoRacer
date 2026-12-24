// Offline TM99 fixed-geometry Gaussian fitting and rendering, in camera optical coordinates.
// Project the covariance of each lidar patch, sort its tile references by depth and
// composite front to back. No sensor or vehicle API is linked here.
#include <cuda_runtime.h>
#include <cub/device/device_radix_sort.cuh>
#include <cstdio>
#include <cmath>
#include <algorithm>

namespace {
using U = unsigned;
using V = float3;
constexpr U MAX_TILES=65535, CAP=3000000;
__device__ inline V operator+(V a,V b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
__device__ inline V operator-(V a,V b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
__device__ inline V operator*(V a,float k){return {a.x*k,a.y*k,a.z*k};}
__device__ inline float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
__device__ inline float clip(float a,float low=0,float high=1){return fminf(high,fmaxf(low,a));}
__device__ inline V clamp3(V a,float low=0,float high=1){
    return {clip(a.x,low,high),clip(a.y,low,high),clip(a.z,low,high)};
}
struct Patch {V p,n;float radius,ratio,height,s,support,lateral;};
struct Light {V c;float alpha,weight;};
struct View {V p,r,d,f;float lens,cx,cy,k1,k2;};
struct Conic {float x,y,xx,xy,yy,z;};
static_assert(sizeof(Patch)==48 && sizeof(View)==68 && sizeof(Light)==20);
struct Buffers {
    Patch *xyz;
    Light *model,*grad;
    Conic *ellipse;
    U *keys,*sorted,*index,*ids,*count;
    uint2 *span;
    uchar3 *photo;
    float *screen;
    size_t bytes;
    void *sort;
};
__global__ void project(Buffers b,View v,int w,int h,int offset,int n,float lens,float cx,float cy,
                        float far,bool trained,float expand){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n)return;
    i+=offset;
    if(trained&&b.model[i].weight<=0)return;
    const Patch p=b.xyz[i];
    V q=p.p-v.p;
    float z=dot(q,v.f);
    if(z<.75f||z>=far)return;
    float u=dot(q,v.r)/z,t=dot(q,v.d)/z;
    float x=cx+lens*u,y=cy+lens*t;
    if(x<-64||x>w+64||y<-64||y>h+64)return;
    // J (r^2 I + r^2 (ratio^2 - 1) nn') J'. Subpixel low-pass variance in pixels.
    float r=fminf(22.f,p.radius*expand*lens/z);
    V a=v.r-v.f*u,c=v.d-v.f*t;
    float stretch=p.ratio*p.ratio-1;
    float ax=dot(a,p.n),ay=dot(c,p.n);
    float xx=r*r*(dot(a,a)+stretch*ax*ax)+.22f;
    float xy=r*r*(dot(a,c)+stretch*ax*ay);
    float yy=r*r*(dot(c,c)+stretch*ay*ay)+.22f;
    float rx=2.75f*sqrtf(xx),ry=2.75f*sqrtf(yy);
    if(x+rx<0||y+ry<0||x-rx>w-1||y-ry>h-1)return;
    int x0=max(0,int(x-rx)/8),x1=min((w-1)/8,int(x+rx)/8);
    int y0=max(0,int(y-ry)/8),y1=min((h-1)/8,int(y+ry)/8);
    float det=1/(xx*yy-xy*xy);
    b.ellipse[i]={x,y,yy*det,-2*xy*det,xx*det,z};
    U k=atomicAdd(b.count,(x1-x0+1)*(y1-y0+1));
    for(int j=y0;j<=y1;j++)for(int l=x0;l<=x1;l++,k++){
        if(k>=CAP)return;
        b.keys[k]=((j*((w+7)/8)+l)<<16)|U(z*1000.f);
        b.index[k]=i;
    }
}
__global__ void ranges(Buffers b,int n){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n)return;
    U k=b.sorted[i]>>16;
    if(!i||b.sorted[i-1]>>16!=k)b.span[k].x=i;
    if(i+1==n||b.sorted[i+1]>>16!=k)b.span[k].y=i+1;
}
__device__ bool sample(const uchar3* img,View v,float x,float y,V& out){
    float r=x*x+y*y,s=1;
    for(int k=0;k<4;k++){
        float b=r*s*s;
        s-=(s-1-b*(v.k1+v.k2*b))/fmaxf(.15f,1-2*r*s*(v.k1+2*v.k2*b));
    }
    x=x*v.lens*s+v.cx;y=y*v.lens*s+v.cy;
    if(!(x>=1&&y>=1&&x<510&&y<382))return false;
    uchar3 q=img[int(y+.5f)*512+int(x+.5f)];
    out=V{float(q.x),float(q.y),float(q.z)}*(1/255.f);
    return true;
}
__device__ float gaussian(Conic a,float x,float y){
    float u=x-a.x,v=y-a.y;
    float q=u*(a.xx*u+a.xy*v)+a.yy*v*v;
    return q>7.56f?0.f:__expf(-.5f*q);
}
__device__ void add(Light* out,V c,float a,float w){
    atomicAdd(&out->c.x,c.x);atomicAdd(&out->c.y,c.y);atomicAdd(&out->c.z,c.z);
    atomicAdd(&out->alpha,a);atomicAdd(&out->weight,w);
}
template<int mode> __global__ void render(Buffers b,View v,int w,int h,float f,float cx,float cy){
    int x=blockIdx.x*8+threadIdx.x,y=blockIdx.y*8+threadIdx.y;
    if(x>=w||y>=h)return;
    const auto span=b.span[blockIdx.y*gridDim.x+blockIdx.x];
    V ref={0,0,0};
    if(mode>=0 && !sample(b.photo,v,(x-cx)/f,(y-cy)/f,ref))return;
    V color={0,0,0};
    float T=1,z=0,front=0;
    for(U k=span.x;k<span.y && T>.012f;k++){
        U i=b.ids[k];
        Conic e=b.ellipse[i];
        float g=gaussian(e,x,y);
        if(!g)continue;
        float a=mode==0?.76f:b.model[i].alpha;
        float weight=T*a*g;
        if(mode==0){
            if(weight>.004f)add(b.grad+i,ref*weight,0,weight);
        }else{
            color=color+b.model[i].c*weight;
            z+=weight*e.z;
            if(T>.5f && T-weight<=.5f)front=e.z;
        }
        T-=weight;
    }
    if(mode<0){
        float* out=b.screen+6*(y*w+x);
        float inv=1/fmaxf(.00001f,1-T);
        out[0]=color.x*inv;out[1]=color.y*inv;out[2]=color.z*inv;
        out[3]=1-T;out[4]=z*inv;out[5]=front;
    }else if(mode>0 && T<.55f){
        // Huber gradient of the composited color including transmittance of later layers.
        V delta=clamp3(ref-color,-.18f,.18f),tail=color;
        float trans=1;
        for(U k=span.x;k<span.y && trans>.012f;k++){
            U i=b.ids[k];
            float g=gaussian(b.ellipse[i],x,y);
            if(!g)continue;
            Light l=b.model[i];
            float a=l.alpha*g,weight=trans*a;
            tail=tail-l.c*weight;
            V deriv=(l.c*trans-tail*(1.f/(1-a)))*g;
            if(weight>.003f)add(b.grad+i,delta*weight,dot(delta,deriv),weight);
            trans-=weight;
        }
    }
}
__global__ void optimize(Buffers b,int n,int epoch){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n)return;
    Light g=b.grad[i],p=b.model[i];
    if(epoch==0){
        p={g.c*(1/fmaxf(g.weight,1.e-8f)),.76f,g.weight};
    }else if(g.weight>0 && p.weight>0){
        float step=(epoch==1?.95f:.65f)/(g.weight+.02f);
        p.c=clamp3(p.c+g.c*step);
        p.alpha=clip(p.alpha+.38f*step*g.alpha,.12f,.975f);
    }
    b.model[i]=p;
    b.grad[i]={{0,0,0},0,0};
}
#define OK(x) do{auto e=(x);if(e!=cudaSuccess){fprintf(stderr,"pix_splat line %d %s\n",__LINE__,cudaGetErrorString(e));return -__LINE__;}}while(0)
int run(Buffers &b,View view,int w,int h,int offset,int n,float f,float cx,float cy,int mode,float scale,float far=58.f){
    const dim3 grid((w+7)/8,(h+7)/8),block(8,8);
    if(grid.x*grid.y>MAX_TILES||n<=0)return -1;
    OK(cudaMemset(b.count,0,sizeof(U)));
    OK(cudaMemset(b.span,0,sizeof(uint2)*grid.x*grid.y));
    project<<<(n+255)/256,256>>>(b,view,w,h,offset,n,f,cx,cy,far,mode!=0,scale);
    U count;
    OK(cudaMemcpy(&count,b.count,sizeof(U),cudaMemcpyDeviceToHost));
    if(count>CAP)return -2;
    if(count){
        OK(cub::DeviceRadixSort::SortPairs(b.sort,b.bytes,b.keys,b.sorted,b.index,b.ids,int(count)));
        ranges<<<(count+255)/256,256>>>(b,count);
    }
    if(mode==0)render<0><<<grid,block>>>(b,view,w,h,f,cx,cy);
    if(mode>0)render<1><<<grid,block>>>(b,view,w,h,f,cx,cy);
    if(mode<0)render<-1><<<grid,block>>>(b,view,w,h,f,cx,cy);
    return 0;
}
struct Arena:Buffers {
    Arena():Buffers{}{}
    int prepare(int n,int pixels){
        OK(cudaMalloc(&xyz,n*sizeof(Patch)));OK(cudaMalloc(&model,n*sizeof(Light)));
        OK(cudaMalloc(&ellipse,n*sizeof(Conic)));OK(cudaMalloc(&grad,n*sizeof(Light)));
        OK(cudaMalloc(&keys,CAP*4));OK(cudaMalloc(&index,CAP*4));
        OK(cudaMalloc(&sorted,CAP*4));OK(cudaMalloc(&ids,CAP*4));OK(cudaMalloc(&count,4));
        OK(cudaMalloc(&span,MAX_TILES*sizeof(uint2)));OK(cudaMalloc(&screen,pixels*6*sizeof(float)));
        OK(cudaMalloc(&photo,512*384*3));
        OK(cub::DeviceRadixSort::SortPairs(nullptr,bytes,keys,sorted,index,ids,int(CAP)));
        OK(cudaMalloc(&sort,bytes));
        return 0;
    }
    ~Arena(){
        cudaFree(xyz);cudaFree(model);cudaFree(grad);cudaFree(ellipse);cudaFree(keys);
        cudaFree(sorted);cudaFree(index);cudaFree(ids);cudaFree(count);cudaFree(span);
        cudaFree(screen);cudaFree(photo);cudaFree(sort);
    }
};
}
extern "C" int fit(int n,Patch* pts,Light* labels,int views,View* poses,uchar3** photos,
                   int* starts,int* ends,int epochs,int width,float radius){
    Arena b;
    if(n<1||views<1||epochs<1||width<80||width>512||radius<1||radius>60)return -4;
    int ret=b.prepare(n,1);
    if(ret)return ret;
    OK(cudaMemcpy(b.xyz,pts,n*sizeof(Patch),cudaMemcpyHostToDevice));
    OK(cudaMemset(b.grad,0,n*sizeof(Light)));
    OK(cudaMemset(b.model,0,n*sizeof(Light)));
    int h=width*3/4;
    for(int j=0;j<epochs;j++){
        for(int i=0;i<views;i++){
            if(starts[i]<0||ends[i]>n||ends[i]<=starts[i])return -5;
            OK(cudaMemcpy(b.photo,photos[i],512*384*3,cudaMemcpyHostToDevice));
            ret=run(b,poses[i],width,h,starts[i],ends[i]-starts[i],width*.491f,(width-1)*.5f,(h-1)*.5f,j,1,radius);
            if(ret)return ret;
        }
        optimize<<<(n+255)/256,256>>>(b,n,j);
    }
    OK(cudaMemcpy(labels,b.model,n*sizeof(Light),cudaMemcpyDeviceToHost));
    return 0;
}
extern "C" int draw(int n,Patch* pts,Light* labels,View* pose,int width,int height,float* result,float scale){
    Arena b;
    if(n<1||width<1||height<1||width>1920||height>1440)return -4;
    int ret=b.prepare(n,width*height);
    if(ret)return ret;
    OK(cudaMemcpy(b.xyz,pts,n*sizeof(Patch),cudaMemcpyHostToDevice));
    OK(cudaMemcpy(b.model,labels,n*sizeof(Light),cudaMemcpyHostToDevice));
    ret=run(b,*pose,width,height,0,n,pose->lens,pose->cx,pose->cy,-1,scale);
    if(ret)return ret;
    OK(cudaMemcpy(result,b.screen,width*height*6*sizeof(float),cudaMemcpyDeviceToHost));
    return 0;
}
