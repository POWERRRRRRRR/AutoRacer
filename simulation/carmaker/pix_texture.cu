// Multi-view radiance for the frozen TM99 ribbon. Only actual source projections
// contribute. The additional preview-only far field never enters the road atlas.
#include <cuda_runtime.h>
#include <cmath>
#include <cstdio>
namespace {
using V=float3;
using Byte=unsigned char;
struct View {V p,r,d,f;float lens,cx,cy,k1,k2;};
__device__ inline float clip(float x,float a=0,float b=1){return fminf(b,fmaxf(a,x));}
__device__ inline V operator+(V a,V b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
__device__ inline V operator-(V a,V b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
__device__ inline V operator*(V a,float s){return {a.x*s,a.y*s,a.z*s};}
__device__ inline float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
__device__ V at(uchar3 p){return {float(p.x),float(p.y),float(p.z)};}
__device__ bool project(View c,V beam,float& u,float& v,float& z){
    z=dot(beam,c.f);
    if(z<.5f)return false;
    float x=dot(beam,c.r)/z,y=dot(beam,c.d)/z;
    if(fabsf(x)>1.48f||fabsf(y)>1.16f)return false;
    float r=x*x+y*y,s=1;
    for(int i=0;i<4;i++){
        const float b=r*s*s;
        s-=(s-1-b*(c.k1+c.k2*b))/fmaxf(.15f,1-2*r*s*(c.k1+2*c.k2*b));
    }
    u=c.cx+c.lens*s*x;v=c.cy+c.lens*s*y;
    return u>=1&&u<510&&v>=1&&v<382;
}
__device__ V color(const uchar3* img,float u,float v){
    int x=int(u),y=int(v);
    float dx=u-x,dy=v-y;
    img+=y*512+x;
    return (at(img[0])*(1-dx)+at(img[1])*dx)*(1-dy)+
           (at(img[512])*(1-dx)+at(img[513])*dx)*dy;
}
__device__ uchar4 pack(V c,int a){
    return {Byte(clip(c.x+.5f,0,255)),Byte(clip(c.y+.5f,0,255)),Byte(clip(c.z+.5f,0,255)),Byte(a)};
}
__device__ float edge(float u,float v){
    return fminf(fminf(u,511-u),fminf(v,383-v));
}
__global__ void paint(const V* road,int cols,int rows,int step,const View* cams,const uchar3* images,
                      const int2* ids,uchar4* result){
    int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x>=cols||y>=rows)return;
    int j=y/step;
    float a=float(y%step)/step,b=float(x)/(cols-1);
    V left=road[2*j]*(1-a)+road[2*j+2]*a,right=road[2*j+1]*(1-a)+road[2*j+3]*a;
    V p=left*(1-b)+right*b;
    float sum=0,best=0;int count=0;
    V total={0,0,0};
    int2 range=ids[j];
    for(int k=range.x;k<range.y;k++){
        View c=cams[k];
        V beam=p-c.p;
        float dist=dot(beam,beam),u,v,z;
        if(dist>200||!project(c,beam,u,v,z))continue;
        float feather=clip(edge(u,v)/42.f);
        float w=(.04f+.96f*feather)/(dist+1);
        w=w*w*w;
        if(w<best*.003f)continue;
        best=fmaxf(best,w);
        total=total+color(images+k*512*384,u,v)*w;
        sum+=w;count++;
    }
    result[y*cols+x]=pack(total*(1.f/fmaxf(sum,1.e-15f)),min(255,count));
}
#define CHECK(x) do{auto e=(x);if(e!=cudaSuccess){fprintf(stderr,"pix_texture line %d %s\n",__LINE__,cudaGetErrorString(e));return -__LINE__;}}while(0)
struct Store {
    View *cams=nullptr;
    uchar3 *images=nullptr;
    V *road=nullptr;
    int2 *ids=nullptr;
    uchar4 *out=nullptr;
    ~Store(){cudaFree(cams);cudaFree(images);cudaFree(road);cudaFree(ids);cudaFree(out);}
};
}
extern "C" int bake(int n,int cols,int step,V* road,int views,View* c,uchar3* images,int2* ids,uchar4* rgb){
    if(n<1||cols<1||step<1||views<1)return -1;
    Store b;
    for(int i=0;i<n;i++)if(ids[i].x<0||ids[i].y>views)return -2;
    CHECK(cudaMalloc(&b.cams,views*sizeof(View)));
    CHECK(cudaMalloc(&b.images,views*512*384*3));
    CHECK(cudaMalloc(&b.road,(n+1)*2*sizeof(V)));
    CHECK(cudaMalloc(&b.ids,n*sizeof(int2)));
    CHECK(cudaMalloc(&b.out,n*cols*step*4));
    CHECK(cudaMemcpy(b.cams,c,views*sizeof(View),cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(b.images,images,views*512*384*3,cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(b.road,road,(n+1)*2*sizeof(V),cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(b.ids,ids,n*sizeof(int2),cudaMemcpyHostToDevice));
    paint<<<dim3((cols+31)/32,(n*step+7)/8),dim3(32,8)>>>(b.road,cols,n*step,step,b.cams,b.images,b.ids,b.out);
    CHECK(cudaMemcpy(rgb,b.out,n*cols*step*4,cudaMemcpyDeviceToHost));
    return 0;
}
namespace {
// Non-road display shading. Prefer a nearby view agreeing with the fitted surface.
// Far samples are displayed separately and never count towards observation support.
__global__ void shade(int w,int h,View camera,const View* source,const uchar3* images,int n,
                      const float* gs,uchar4* result){
    int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x>=w||y>=h)return;
    const int id=y*w+x;
    const float* a=gs+id*6;
    const float opacity=a[3];
    const bool known=opacity>=.55f;
    const V prior={255*a[0],255*a[1],255*a[2]};
    V dir=camera.f+camera.r*((x-camera.cx)/camera.lens)+camera.d*((y-camera.cy)/camera.lens);
    float distance=opacity>.18f ? a[4] : 34.f;
    V hit=camera.p+dir*distance;
    V total={0,0,0};
    float wsum=0,top=0;
    float norm=dot(dir,dir);
    for(int j=0;j<n;j++){
        View c=source[j];
        V ray=hit-c.p;
        float u,v,z;
        if(!project(c,ray,u,v,z))continue;
        float cosine=dot(dir,ray)*rsqrtf(norm*dot(ray,ray));
        if(cosine<.77f)continue;
        V delta=c.p-camera.p;
        float score=clip(edge(u,v)/21.f)/((1+.19f*dot(delta,delta))*(1+16*(1-cosine)));
        if(score*score<.0001f*top)continue;
        V obs=color(images+j*512*384,u,v);
        V diff=obs-prior;
        if(known)score/=1+dot(diff,diff)/20480.f;
        float weight=score*score;
        top=fmaxf(top,weight);
        total=total+obs*weight;
        wsum+=weight;
    }
    V obs=total*(1.f/fmaxf(wsum,1.e-9f));
    if(known){
        float gate=.88f*clip(wsum*64);
        obs=prior*(1-gate)+obs*gate;
    }
    result[id]=pack(obs,known?255:(wsum>1.e-8f?80:0));
}
}
extern "C" int texture(int w,int h,View* target,int n,View* source,uchar3* images,float* gs,uchar4* out){
    if(w<=0||h<=0||w>1920||h>1440||n<1||n>64)return -1;
    Store b;
    CHECK(cudaMalloc(&b.cams,n*sizeof(View)));
    CHECK(cudaMalloc(&b.images,n*512*384*3));
    CHECK(cudaMalloc(&b.road,w*h*6*sizeof(float)));
    CHECK(cudaMalloc(&b.out,w*h*4));
    CHECK(cudaMemcpy(b.cams,source,n*sizeof(View),cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(b.images,images,n*512*384*3,cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(b.road,gs,w*h*6*sizeof(float),cudaMemcpyHostToDevice));
    shade<<<dim3((w+31)/32,(h+7)/8),dim3(32,8)>>>(w,h,*target,b.cams,b.images,n,
                                                  reinterpret_cast<float*>(b.road),b.out);
    CHECK(cudaMemcpy(out,b.out,w*h*4,cudaMemcpyDeviceToHost));
    return 0;
}
