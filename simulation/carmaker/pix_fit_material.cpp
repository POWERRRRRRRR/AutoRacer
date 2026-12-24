// World-space texture generation. A production pixel can contribute only
// after passing both the survey depth buffer and inter-camera consistency.
#include <opencv2/opencv.hpp>
#include <cmath>
#include <algorithm>
#include <vector>
#include <string>
namespace {
using V = cv::Vec3f;
struct Node{ V p; float w,dx,dy; };
static_assert(sizeof(Node)==24);
struct Ray {float u,v,z;};
constexpr int K=8,P=6;
struct Camera {
    V eye;
    cv::Matx33f R;
    float f,cx,cy,k1,k2;
    cv::Mat image;
    explicit Camera(const double *q){
        eye=V(q[0],q[1],q[2]);
        for(int k=0;k<9;k++)R.val[k]=q[3+k];
        f=2*q[12];cx=2*q[13]+.5f;cy=2*q[14]+.5f;k1=q[15];k2=q[16];
    }
    Ray project(const V& p)const{
        auto q=R*(p-eye);
        float z=q[2];
        if(z<.75f || z>24.f || std::abs(q[0])>z*1.22f || std::abs(q[1])>z*.94f)return {0,0,0};
        float x=q[0]/z,y=q[1]/z,r=x*x+y*y,g=1;
        for(int it=0;it<4;it++){
            float a=r*g*g;
            g-=(g-1-a*(k1+k2*a))/std::max(.15f,1-2*r*g*(k1+2*k2*a));
        }
        x=x*f*g+cx;y=y*f*g+cy;
        if(!(x>=6&&x<=1017&&y>=6&&y<=761))return {0,0,0};
        return {x,y,z};
    }
    static V sample(const cv::Mat& image, Ray r){
        int i=int(r.u),j=int(r.v);
        float x=r.u-i,y=r.v-j;
        auto a=image.ptr<cv::Vec3b>(j)+i;
        auto b=image.ptr<cv::Vec3b>(j+1)+i;
        return (V(a[0])*(1-x)+V(a[1])*x)*(1-y)+(V(b[0])*(1-x)+V(b[1])*x)*y;
    }
    V rgb(Ray r)const{return sample(image,r);}
#ifdef PIX_NATIVE_DETAIL
    cv::Mat full;
    V detail(const char* src,int id,float u,float v){
        if(full.empty()){
            full=cv::imread(std::string(src)+"/"+std::to_string(id)+".jpg",cv::IMREAD_COLOR);
            if(full.cols!=2*image.cols||full.rows!=2*image.rows)
                throw std::runtime_error("invalid native photo dimensions");
        }
        // The texture and the consensus must use the same optical ray.
        return sample(full,{2*u+.5f,2*v+.5f,1});
    }
#endif
};
struct Match{ int camera; float w;V rgb;};
struct Votes {
    int n=0;
    Match v[K];
    void insert(int k,float w,V rgb){
        int i=n;
        if(i==K && v[K-1].w>=w)return;
        for(;i>0&&v[i-1].w<w;i--)if(i<K)v[i]=v[i-1];
        v[i]={k,w,rgb};n=std::min(n+1,K);
    }
};
float error(V v){return (.25f*std::abs(v[0])+.50f*std::abs(v[1])+.25f*std::abs(v[2]));}
float median(float* x,int n){
    std::sort(x,x+n);
    return (x[n/2]+x[(n-1)/2])*.5f;
}
V centre(const Votes& votes){
    float x[K];V rgb;
    for(int c=0;c<3;c++){
        for(int i=0;i<votes.n;i++)x[i]=votes.v[i].rgb[c];
        rgb[c]=median(x,votes.n);
    }
    return rgb;
}
void solve(int n,int w,int h,const int* ids,const double* poses,const char* src,
           const Node* grid,float* updates,unsigned char* output,bool layered){
    int cells=w*h;
    int total=(layered?4:2)*cells;
    std::vector<Votes> candidates(total);
    std::vector<Camera> photos;
    std::vector<Ray> rays(total);
    std::vector<int> indices;
    for(int j=0;j<total;j++)if(grid[j].w>0)indices.push_back(j);
    for(int k=0;k<n;k++){
        photos.emplace_back(poses+17*k);
        auto& c=photos.back();
        cv::Mat1f z(192,256,1.e4f);
        int size=0;
        for(auto j:indices){
            auto r=rays[j]=c.project(grid[j].p);
            if(r.z>0){
                // A nearby post spans multiple depth cells. Test every
                // sheet against the same camera, including the opposite bank.
                int x=int(r.u*.25f),y=int(r.v*.25f);
                int pad=layered && r.z<5.f ? 1:0;
                for(int v=y-pad;v<=y+pad;v++)
                    for(int u=x-pad;u<=x+pad;u++)z(v,u)=std::min(z(v,u),r.z);
                size++;
            }
        }
        if(size<15)continue;
        cv::erode(z,z,cv::Mat(),cv::Point(-1,-1),1);
        c.image=cv::imread(std::string(src)+"/"+std::to_string(ids[k])+".jpg",cv::IMREAD_REDUCED_COLOR_2);
        if(c.image.rows!=768 || c.image.cols!=1024)throw std::runtime_error("original photo");
        for(auto j:indices){
            auto r=rays[j];
            if(!r.z || r.z>z(int(r.v*.25f),int(r.u*.25f))+.23f+r.z*.022f)continue;
            auto& g=grid[j];
            auto delta=g.p-c.eye;
            float inv=1.f/std::sqrt(delta.dot(delta));
            float facing=(g.dx*delta[0]+g.dy*delta[1])*inv;
            if(facing<.12f)continue;
            float border=std::min({r.u,1024-r.u,r.v,768-r.v});
            V rgb=c.rgb(r);
            float clip=(rgb[1]<8||rgb[1]>248)?.33f:1.f;
            float weight=clip*std::min(1.f,border/95.f)*facing*inv;
            candidates[j].insert(k,weight,rgb);
        }
    }
    // Discrete range refinement. Estimate the local exposure in each view
    // and penalise moving the measured surface without photometric support.
    std::vector<int> choice(total,-1);
    std::vector<V> surface(total);
    std::vector<float> confidence(total);
    std::vector<V> consensus(total);
    for(auto j:indices){
        auto& votes=candidates[j];auto& g=grid[j];
        surface[j]=g.p;
        if(votes.n<2)continue;
        auto mid=centre(votes);
        int best=-1,count=0;float sum=0,weight=0;
        for(int i=0;i<votes.n;i++){
            auto &m=votes.v[i];float d=error(m.rgb-mid);
            if(d<39)count++;
            float q=m.w/(1.f+d*d/324.f);
            if(q>weight){weight=q;best=i;}
            sum+=q;
        }
        if(count<2 || best<0 || weight<.002f)continue;
        V normal(g.dx,g.dy,0);
        float prior=0.f,offset=0.f;
        // Under occlusion a better colour match can move the wall towards a
        // foreground branch. Preserve measured ranges on multi-return grids.
        if(count>=3 && !layered){
            for(int d : {0,-1,1}){
                V p=g.p+normal*(.036f*d);
                float total=0.f,mass=0.f;
                for(int k=0;k<votes.n;k++){
                    auto &m=votes.v[k];
                    auto &c=photos[m.camera];auto r=c.project(p);
                    if(!r.z)continue;
                    total+=m.w*std::min(36.f,error(c.rgb(r)-mid));
                    mass+=m.w;
                }
                float score=total/std::max(mass,1.e-6f)+std::abs(d)*(1.f+g.w);
                if(!d || score<prior){offset=.036f*d;prior=score;}
            }
        }
        updates[j]=offset;
        surface[j]=g.p+normal*offset;
        choice[j]=votes.v[best].camera;
        consensus[j]=mid;
        confidence[j]=std::min(1.f,sum*11.f)*std::min(1.f,count*.29f);
    }
    // Spatial label regularisation. Use one observation for detail and a
    // robust consensus for slow exposure changes, not an RGB mean of edges.
    for(int j:indices){
        int x=j%w,y=j/w%h,b=j/cells;
        if(x==w-1||y==h-1)continue;
        int quad[4]={j,j+1,j+w,j+w+1};
        bool valid=true;
        for(int k:quad)if(!grid[k].w||cv::norm(surface[j]-surface[k])>.48)valid=false;
        if(!valid)continue;
        auto &votes=candidates[j];
        if(choice[j]<0)continue;
        V target=centre(votes);
        int pick=-1;float best=0.f;
        Ray uv[4];
        for(int m=0;m<votes.n;m++){
            auto &r=votes.v[m];float err=error(r.rgb-target);
            float w0=r.w/(1.f+err*err/484.f);
            for(int k:quad)if(choice[k]==r.camera)w0*=1.42f;
            if(w0<=best||err>45)continue;
            auto &c=photos[r.camera];
            Ray uv1[4];bool visible=true;
            int supported=0;
            for(int k=0;k<4;k++){
                uv1[k]=c.project(surface[quad[k]]);
                if(!uv1[k].z)visible=false;
                if(layered){
                    auto &observed=candidates[quad[k]];
                    for(int t=0;t<observed.n;t++)if(observed.v[t].camera==r.camera){
                        ++supported;break;
                    }
                }
            }
            if(layered && supported<3)continue;
            if(!visible)continue;
            pick=m;best=w0;
            std::copy(uv1,uv1+4,uv);
        }
        if(pick<0)continue;
        V shift=(target-votes.v[pick].rgb)*.63f;
        auto& c=photos[votes.v[pick].camera];
        V correction[4];
        if(layered){
            for(int k=0;k<4;k++){
                V residual=consensus[quad[k]]-c.rgb(uv[k]);
                float amount=choice[quad[k]]<0?0.f:std::min(.62f,12.f/(1.f+error(residual)));
                correction[k]=residual*amount;
            }
        }
        for(int dy=0;dy<P;dy++){
            float fy=(dy+.5f)/P;
            for(int dx=0;dx<P;dx++){
                float fx=(dx+.5f)/P;
                float u=0,v=0,q=0;
                V local(0,0,0);
                for(int k=0;k<4;k++){
                    float a=((k&1)?fx:1-fx)*((k&2)?fy:1-fy);
                    u+=uv[k].u*a;v+=uv[k].v*a;q+=a*confidence[quad[k]];
                    if(layered)local+=correction[k]*a;
                }
                if(layered)shift=local;
#ifdef PIX_NATIVE_DETAIL
                V rgb=c.detail(src,ids[votes.v[pick].camera],u,v)+shift;
#else
                V rgb=c.rgb({u,v,1})+shift;
#endif
                auto dst=output+4*(((b*(h-1)+y)*P+dy)*(w-1)*P+x*P+dx);
                for(int k=0;k<3;k++)dst[k]=cv::saturate_cast<unsigned char>(rgb[2-k]);
                dst[3]=cv::saturate_cast<unsigned char>(255.f*q);
            }
        }
    }
}
}
extern "C" int material(int n,int w,int h,const int* ids,const double* poses,const char* src,
                         const Node* grid,float* updates,unsigned char* output) {
    if(n<1||n>600||w<2||w>480||h!=81)return -1;
    try {solve(n,w,h,ids,poses,src,grid,updates,output,false);return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return -2;}
}
extern "C" int material_layers(int n,int w,int h,const int* ids,const double* poses,const char* src,
                         const Node* grid,float* updates,unsigned char* output) {
    if(n<1||n>600||w<2||w>480||h!=81)return -1;
    try {solve(n,w,h,ids,poses,src,grid,updates,output,true);return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return -2;}
}
