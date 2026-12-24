// Offline world-space refinement of a 32-byte Mip page. Each exposure
// first builds a visibility buffer. The second pass measures a signed
// intensity difference along the same 3D tangent in all observing cameras.
#include <cuda_runtime.h>
#include <cstdint>
#include <cmath>

namespace {
struct Point {
    float x,y,z;
    uchar4 scale, q, c;
    unsigned char sh[8];
};
static_assert(sizeof(Point)==32, "field layout");
struct Vote { float sum, weight, absSum, adjustment, count, minI, maxI, tangent; };
constexpr int W=1024,H=768;
__device__ inline float dot3(const float *a,float3 p){
    return a[0]*p.x+a[1]*p.y+a[2]*p.z;
}
__device__ inline float3 space(const float *m,float3 r){
    return make_float3(dot3(m+3,r),dot3(m+6,r),dot3(m+9,r));
}
__device__ inline float2 lens(const float *m,float3 p){
    float x=p.x/p.z,y=p.y/p.z,rr=x*x+y*y,g=1.f;
    #pragma unroll
    for(int j=0;j<5;j++){
        float z=rr*g*g;
        g-=(g-1.f-z*(m[15]+m[16]*z))/fmaxf(.15f,1.f-2.f*rr*g*(m[15]+2.f*z*m[16]));
    }
    return make_float2(2.f*(x*g*m[12]+m[13])+.5f,2.f*(y*g*m[12]+m[14])+.5f);
}
__device__ inline float sample(const uint8_t *im,float u,float v){
    int x=int(u),y=int(v);u-=x;v-=y;
    const uint8_t *p=im+y*W+x;
    return (p[0]*(1-u)+p[1]*u)*(1-v)+(p[W]*(1-u)+p[W+1]*u)*v;
}
__device__ inline float3 tangent(uchar4 q,bool axis){
    float a=q.x-128.f,b=q.y-128.f,c=q.z-128.f,d=q.w-128.f;
    float k=2.f/fmaxf(1.f,a*a+b*b+c*c+d*d);
    if(axis)return make_float3((b*c-a*d)*k,1-(b*b+d*d)*k,(c*d+a*b)*k);
    return make_float3(1-(c*c+d*d)*k,(b*c+a*d)*k,(b*d-a*c)*k);
}
template<bool collect>
__global__ void project(const Point *points,int n,const float *cam,const uint8_t *im,
                        unsigned *depth,Vote *acc,int offset){
    int i=blockIdx.x*blockDim.x+threadIdx.x, view=blockIdx.y+offset;
    if(i>=n)return;
    const Point& point=points[i];
    const float *m=cam+17*view;
    float3 r=make_float3(point.x-m[0],point.y-m[1],point.z-m[2]);
    float3 p=space(m,r);
    if(p.z<1.f||p.z>34.f||fabsf(p.x)>.98f*p.z||fabsf(p.y)>.71f*p.z)return;
    float2 uv=lens(m,p);
    if(!(uv.x>16&&uv.y>16&&uv.x<W-17&&uv.y<H-17))return;
    int j=(blockIdx.y*(H/2)+int(uv.y*.5f))*(W/2)+int(uv.x*.5f);
    uchar4 s=point.scale;
    if(!collect){
        if(s.w>=42)atomicMin(depth+j,__float_as_uint(p.z));
        return;
    }
    if(s.w<40||s.x>116||s.y>116)return;
    float front=__uint_as_float(depth[j]);
    if(front<1||front>35||p.z-front>fmaxf(.08f,.012f*p.z))return;
    bool axis=s.y>s.x;
    float rad=exp2f((axis?s.y:s.x)*.0625f-10.f);
    float radius=rad*m[12]*2/p.z;
    if(radius<.9f||radius>14.f)return;
    float3 t=space(m,tangent(point.q,axis));
    float3 end=make_float3(p.x+t.x*rad*.77f,p.y+t.y*rad*.77f,p.z+t.z*rad*.77f);
    float2 v=lens(m,end);
    float dx=v.x-uv.x,dy=v.y-uv.y,len2=dx*dx+dy*dy;
    if(!(len2>.45f&&len2<162.f))return;
    im+=view*W*H;
    float pos=sample(im,uv.x+dx,uv.y+dy),neg=sample(im,uv.x-dx,uv.y-dy);
    float mid=sample(im,uv.x,uv.y),avg=(pos+neg+2*mid)*.25f;
    float old=point.c.x*.299f+point.c.y*.587f+point.c.z*.114f;
    if(fabsf(old-avg)>39.f||mid<10||mid>246||pos<4||neg<4||pos>251||neg>251)return;
    float diff=fminf(48.f,fmaxf(-48.f,(pos-neg)*.5f));
    float conf=1.f/(1.f+fabsf(old-avg)*.035f);
    // Atomic sums are not used. Launches for a point are ordered by view.
    Vote &a=acc[i];
    a.sum+=conf*diff;a.weight+=conf;a.absSum+=conf*fabsf(diff);
    a.adjustment+=conf*fminf(9.f,fmaxf(-9.f,mid-avg));
    if(a.count==0)a.minI=a.maxI=float(view);
    a.maxI=float(view);a.count+=1;
    a.tangent=axis?1.f:0.f;
}
__global__ void refine(Point *points,int n,Vote *acc,Point *children,int *accepted,int limit){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n)return;
    Vote a=acc[i];Point q=points[i];
    if(a.count<3||a.weight<1.65f||a.maxI-a.minI<2)return;
    float coherence=fabsf(a.sum)/fmaxf(1.e-6f,a.absSum);
    if(coherence<.84f||fabsf(a.sum)<a.weight*4.5f)return;
    // Reduction is limited by two-view consistency and sampled angular extent.
    // Select by original index outside this kernel, avoiding atomic ordering.
    bool axis=a.tangent>.5f;
    float3 dir=tangent(q.q,axis);
    float r=exp2f((axis?q.scale.y:q.scale.x)*.0625f-10.f)*.68f;
    int change=__float2int_rn(fminf(30.f,fmaxf(-30.f,a.sum/a.weight*.93f)));
    int shift=__float2int_rn(a.adjustment/a.weight*.45f);
    Point left=q,right=q;
    left.x-=r*dir.x;left.y-=r*dir.y;left.z-=r*dir.z;
    right.x+=r*dir.x;right.y+=r*dir.y;right.z+=r*dir.z;
    // Two equal lobes approximate the original covariance and integrated density.
    if(axis)right.scale.y=left.scale.y=q.scale.y-9;
    else right.scale.x=left.scale.x=q.scale.x-9;
    left.scale.w=right.scale.w=__float2int_rn(q.scale.w*.785f);
    unsigned char* l=&left.c.x,*h=&right.c.x;
    for(int c=0;c<3;++c){
        int color=l[c]+shift;
        l[c]=max(0,min(255,color-change));h[c]=max(0,min(255,color+change));
    }
    points[i]=left;children[i]=right;
    accepted[i]=min(limit,__float2int_rn(100*coherence*fabsf(a.sum)/sqrtf(a.weight)));
}
struct Buffer {
    void* ptr=nullptr;
    ~Buffer(){if(ptr)cudaFree(ptr);}
};
}
#define CHECK(x) do{auto status=(x);if(status!=cudaSuccess)return int(status);}while(0)
extern "C" int fit_detail(int n,Point *src,int views,const float *cam,const uint8_t *images,
                          Point *children,int *accepted){
    if(n<=0||views<3||views>500||n>2500000)return -1;
    Buffer model,cameras,exposures,depth,acc,split,mask;
    CHECK(cudaMalloc(&model.ptr,n*sizeof(Point)));
    CHECK(cudaMalloc(&split.ptr,n*sizeof(Point)));
    CHECK(cudaMalloc(&mask.ptr,n*sizeof(int)));
    CHECK(cudaMalloc(&cameras.ptr,views*17*sizeof(float)));
    CHECK(cudaMalloc(&exposures.ptr,views*W*H));
    CHECK(cudaMalloc(&depth.ptr,W*H));
    CHECK(cudaMalloc(&acc.ptr,n*sizeof(Vote)));
    CHECK(cudaMemcpy(model.ptr,src,n*sizeof(Point),cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(cameras.ptr,cam,views*17*sizeof(float),cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(exposures.ptr,images,views*W*H,cudaMemcpyHostToDevice));
    CHECK(cudaMemset(acc.ptr,0,n*sizeof(Vote)));
    CHECK(cudaMemset(mask.ptr,0,n*sizeof(int)));
    CHECK(cudaMemset(split.ptr,0,n*sizeof(Point)));
    int grid=(n+255)/256;
    for(int k=0;k<views;k++){
        CHECK(cudaMemset(depth.ptr,0x7f,W*H));
        project<false><<<grid,256>>>((Point*)model.ptr,n,(float*)cameras.ptr,(uint8_t*)exposures.ptr,
                                  (unsigned*)depth.ptr,(Vote*)acc.ptr,k);
        project<true><<<grid,256>>>((Point*)model.ptr,n,(float*)cameras.ptr,(uint8_t*)exposures.ptr,
                                 (unsigned*)depth.ptr,(Vote*)acc.ptr,k);
    }
    refine<<<grid,256>>>((Point*)model.ptr,n,(Vote*)acc.ptr,(Point*)split.ptr,(int*)mask.ptr,65535);
    CHECK(cudaGetLastError());
    CHECK(cudaMemcpy(src,model.ptr,n*sizeof(Point),cudaMemcpyDeviceToHost));
    CHECK(cudaMemcpy(children,split.ptr,n*sizeof(Point),cudaMemcpyDeviceToHost));
    CHECK(cudaMemcpy(accepted,mask.ptr,n*sizeof(int),cudaMemcpyDeviceToHost));
    return 0;
}
