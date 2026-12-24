// Research-only Mip-Splatting adapter. All state belongs to one tile.
// Parameters: xyz, linear RGB coefficients (display space), scales, quaternion
// (wxyz), opacity, minimum footprint, 3 first-order directional RGB coefficients.
#include <cuda_runtime.h>
#include <cstdio>
#include <cmath>
#include <stdexcept>
#include <vector>
#include "rasterizer.h"

namespace {
constexpr int stride = 24;
constexpr int dim = 3;
void check(cudaError_t rc) {
    if (rc != cudaSuccess) throw std::runtime_error(cudaGetErrorString(rc));
}
struct Buffer {
    char* data = nullptr;
    size_t size = 0;
    char* reserve(size_t n) {
        if (n > size) {
            if (data) check(cudaFree(data));
            data = nullptr;
            size = 0;
            check(cudaMalloc(&data, n));
            size = n;
        }
        return data;
    }
    ~Buffer() { if(data) cudaFree(data); }
};
struct Fields {
    float *p, *rgb, *scale, *rot, *alpha;
    __host__ Fields(float* b, int n) :
        p(b), rgb(p+3*n), scale(rgb+3*n), rot(scale+dim*n), alpha(rot+4*n) {}
};
struct Tile {
    int n, w, h;
    Buffer geom, bin, image;
    std::vector<void*> owned;
    float *ref, *x, *m, *v, *camera, *out, *extra, *pixgrad, *othergrad,
          *raw, *grad, *conic, *scratch, *uv, *offset;
    unsigned char* target;
    int* radii;
    template<class T> void alloc(T*& ptr, size_t count) {
        check(cudaMalloc(&ptr, count*sizeof(T)));
        owned.push_back(ptr);
        check(cudaMemset(ptr, 0, count*sizeof(T)));
    }
    ~Tile() { for (void* ptr:owned) cudaFree(ptr); }
    void init(int count, int width, int height, const float* input) {
        n=count;w=width;h=height;
        const size_t np=n*stride, px=w*h;
        alloc(ref,np);alloc(x,np);alloc(m,np);alloc(v,np);
        alloc(camera,40);alloc(target,px*3);alloc(out,px*3);alloc(pixgrad,px*3);
        alloc(extra,px*7);alloc(othergrad,px*7);alloc(offset,px*2);
        alloc(raw,14*(n+4));alloc(grad,14*(n+4));alloc(conic,4*n);alloc(uv,3*n);
        alloc(scratch,9*n);alloc(radii,n);
        check(cudaMemcpy(ref,input,np*sizeof(float),cudaMemcpyHostToDevice));
        check(cudaMemcpy(x,ref,np*sizeof(float),cudaMemcpyDeviceToDevice));
    }
};
__device__ float clampf(float x, float lo, float hi) {return fminf(hi,fmaxf(x,lo));}
__device__ void direction(const float* a,const float* eye,float* d){
    float norm=1.e-9f;
    for(int k=0;k<3;k++){d[k]=a[k]-eye[k];norm+=d[k]*d[k];}
    for(int k=0;k<3;k++)d[k]*=rsqrtf(norm);
}
__global__ void unpack(int count,const float* params,const float* eye,Fields dst){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=count)return;
    const float* a=params+i*stride;
    float f[3];direction(a,eye,f);
    float alpha=a[13];
    for(int j=0;j<3;j++){
        dst.p[3*i+j]=a[j];
        float c=a[3+j];
        for(int k=0;k<3;k++)c+=a[15+3*j+k]*f[k];
        dst.rgb[3*i+j]=clampf(c,0.f,1.f);
    }
    for(int k=0;k<dim;k++){
        float s=a[6+k];
        float filtered=sqrtf(s*s+a[14]*a[14]);
        alpha*=s/filtered;
        s=filtered;
        dst.scale[dim*i+k]=s;
    }
    for(int k=0;k<4;k++)dst.rot[i*4+k]=a[9+k];
    dst.alpha[i]=alpha;
}
__global__ void loss(int w,int h,const unsigned char* obs,const float* pred,float* grad,float edge){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    int np=w*h;
    if(i>=np*3)return;
    int j=i%np;
    float residual=pred[i]-float(obs[i])/255.f;
    float g=residual*rsqrtf(residual*residual+.0009f);
    if(edge>0){
        int step[4]={-1,1,-w,w};
        bool valid[4]={j%w>0,j%w<w-1,j>=w,j<np-w};
        for(int k=0;k<4;k++)if(valid[k]){
            int t=i+step[k];
            float d=residual-(pred[t]-float(obs[t])/255.f);
            g+=edge*d*rsqrtf(d*d+.0016f);
        }
    }
    grad[i]=g;
}
__global__ void adam(int n,const int* radii,const float* ref,float* x,float* m,float* v,
                     Fields raw, Fields grad,const float* eye,int iter,float lr,float view){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n||radii[i]<=0)return;
    int b=i*stride;
    const float* anchor=ref+b;
    float* a=x+b;
    float dir[3];direction(a,eye,dir);
    float dx[stride]={};
    float base=anchor[6];
    for(int k=0;k<3;k++){
        dx[k]=grad.p[3*i+k];
        dx[3+k]=grad.rgb[3*i+k];
        for(int j=0;j<3;j++)dx[15+k*3+j]=dx[3+k]*dir[j];
    }
    dx[13]=grad.alpha[i]*raw.alpha[i]/a[13];
    for(int j=0;j<dim;j++){
        float s=a[6+j],sm=raw.scale[i*dim+j];
        dx[6+j]=grad.scale[dim*i+j]*s/sm;
        dx[6+j]+=grad.alpha[i]*raw.alpha[i]*(1.f/s-s/(sm*sm));
    }
    float dot=0;
    for(int j=0;j<4;j++)dot+=grad.rot[4*i+j]*a[9+j];
    for(int j=0;j<4;j++)dx[9+j]=grad.rot[4*i+j]-dot*a[9+j];
    for(int k=0;k<stride;k++){
        if(k==14||!isfinite(dx[k]))continue;
        int j=b+k;
        float rate=k<3?.013f*base:k<6?.018f:k<9?.015f*base:k<13?.003f:k==13?.024f:.0035f*view;
        float g=dx[k];
        float avg=.9f*m[j]+.1f*g, sq=.99f*v[j]+.01f*g*g;
        m[j]=avg;v[j]=sq;
        float t=a[k]-rate*lr*avg*rsqrtf(sq+1.e-12f);
        if(k<3)t=clampf(t,anchor[k]-.52f*base,anchor[k]+.52f*base);
        else if(k<6)t=clampf(t,.001f,.999f);
        else if(k<9)t=clampf(t,.18f*anchor[k],1.95f*anchor[k]);
        else if(k==13)t=clampf(t,.004f,.997f);
        else if(k>=15)t=clampf(t,-.18f,.18f);
        a[k]=t;
    }
    float norm=1.e-12f;
    for(int j=0;j<4;j++)norm+=a[9+j]*a[9+j];
    for(int j=0;j<4;j++)a[9+j]*=rsqrtf(norm);
}
}
extern "C" void* init_tile(int n,int w,int h,const float* params){
    Tile* t=new Tile;
    try{t->init(n,w,h,params);return t;}
    catch(const std::exception& e){fprintf(stderr,"init %s\n",e.what());delete t;return nullptr;}
}
extern "C" void close_tile(Tile* t){delete t;}
extern "C" int save_tile(Tile* t,float* x){
    return cudaMemcpy(x,t->x,t->n*stride*sizeof(float),cudaMemcpyDeviceToHost);
}
extern "C" int step_tile(Tile* t,const float* cam,const unsigned char* rgb,
                         float* pred,int itr,float rate,float edge,float directional){
    try{
        int n=t->n,w=t->w,h=t->h,px=w*h;
        int padded=(n+3)&~3;
        Fields raw(t->raw,padded),grad(t->grad,padded);
        float* c=t->camera;
        check(cudaMemcpy(c,cam,40*sizeof(float),cudaMemcpyHostToDevice));
        unpack<<<(n+255)/256,256>>>(n,t->x,c+32,raw);
        int r=CudaRasterizer::Rasterizer::forward(
            [t](size_t n){return t->geom.reserve(n);},
            [t](size_t n){return t->bin.reserve(n);},
            [t](size_t n){return t->image.reserve(n);},
            n,0,0,c+35,w,h,raw.p,nullptr,raw.rgb,raw.alpha,raw.scale,1.f,raw.rot,nullptr,
            c,c+16,c+32,cam[38],cam[39],
            .1f,t->offset,
            false,t->out,
            t->radii,false);
        if(pred)check(cudaMemcpy(pred,t->out,px*3*sizeof(float),cudaMemcpyDeviceToHost));
        if(rgb){
            check(cudaMemcpy(t->target,rgb,px*3,cudaMemcpyHostToDevice));
            loss<<<(px*3+255)/256,256>>>(w,h,t->target,t->out,t->pixgrad,edge);
            check(cudaMemset(t->grad,0,14*padded*sizeof(float)));
            check(cudaMemset(t->conic,0,4*n*sizeof(float)));
            check(cudaMemset(t->uv,0,3*n*sizeof(float)));
            check(cudaMemset(t->scratch,0,9*n*sizeof(float)));
            CudaRasterizer::Rasterizer::backward(
                n,0,0,r,c+35,w,h,raw.p,nullptr,raw.rgb,raw.scale,1.f,raw.rot,nullptr,
                c,c+16,c+32,cam[38],cam[39],
                .1f,t->offset,
                t->radii,t->geom.data,t->bin.data,t->image.data,t->pixgrad,
                t->uv,t->conic,grad.alpha,grad.rgb,grad.p,t->scratch,nullptr,grad.scale,grad.rot,false);
            adam<<<(n+255)/256,256>>>(n,t->radii,t->ref,t->x,t->m,t->v,raw,grad,c+32,itr,rate,directional);
        }
        check(cudaGetLastError());return r;
    } catch(const std::exception& e){fprintf(stderr,"step %s\n",e.what());return -1;}
}

// Project the measured left/right road strips with perspective-correct UVs.
// Output u, v, positive z. Cells are monotonically ordered along the survey.
extern "C" void road_uv(int w,int h,int rows,const float* edges,float* out) {
    for(int k=0;k<2*(rows-1);++k){
        const float* a=edges+3*k;
        const float* b=a+3;
        const float* c=a+6;
        if(a[2]<.01f || b[2]<.01f || c[2]<.01f)continue;
        int x0=fmaxf(0,ceilf(fminf(a[0],fminf(b[0],c[0]))));
        int x1=fminf(w-1,floorf(fmaxf(a[0],fmaxf(b[0],c[0]))));
        int y0=fmaxf(0,ceilf(fminf(a[1],fminf(b[1],c[1]))));
        int y1=fminf(h-1,floorf(fmaxf(a[1],fmaxf(b[1],c[1]))));
        float vx=b[0]-a[0],vy=b[1]-a[1],wx=c[0]-a[0],wy=c[1]-a[1];
        float det=vx*wy-vy*wx;
        if(fabsf(det)<1e-9f)continue;
        for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
            float p=((x-a[0])*wy-(y-a[1])*wx)/det;
            float q=((y-a[1])*vx-(x-a[0])*vy)/det;
            if(p<-.00001f || q<-.00001f || p+q>1.00001f)continue;
            float u=(1-p-q)/a[2],v=p/b[2],t=q/c[2];
            float z=1.f/(u+v+t);
            float* pixel=out+3*(y*w+x);
            if(pixel[2]>0 && pixel[2]<=z)continue;
            pixel[0]=383.f*((k&1)?1-v*z:v*z);
            pixel[1]=10.f*(k/2+((k&1)?v+t:t)*z);
            pixel[2]=z;
        }
    }
}
