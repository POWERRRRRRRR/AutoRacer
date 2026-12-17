// Full-resolution point classification and grid projection. No image decimation.
// Build explicitly offline: c++ -O3 -std=c++17 -shared -fPIC -fopenmp ...
#include <cmath>
#include <cstdint>
#include <vector>
#include <omp.h>
extern "C" int indoor_project(const float* xyz,const float* confidence,int count,
 const double* plane,const double* transform,double ox,double oy,double resolution,
 int width,int height,double floor_tol,double obstacle_min,double obstacle_max,
 double max_range,int threads,int* free_count,int* occupied_count,uint8_t* pixel) {
 if(!xyz||!confidence||!plane||!transform||!free_count||!occupied_count||!pixel||
    count<1||width<1||height<1||width*height>250000||resolution<=0||threads<1||threads>8) return -1;
 const int cells=width*height;
 std::vector<int> local_free(threads*cells,0),local_occupied(threads*cells,0);
 const double scale=std::sqrt(1+plane[0]*plane[0]+plane[1]*plane[1]);
 #pragma omp parallel num_threads(threads)
 {
 const int offset=omp_get_thread_num()*cells;
 #pragma omp for schedule(static)
 for(int i=0;i<count;++i){
  pixel[i]=0;const double x=xyz[3*i],y=xyz[3*i+1],z=xyz[3*i+2];
  if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)||!(confidence[i]<60)||!(x>.55&&x<max_range&&x<7))continue;
  const double h=(z-plane[0]*x-plane[1]*y-plane[2])/scale;
  const bool free=std::abs(h)<floor_tol,occupied=h>obstacle_min&&h<obstacle_max;
  if(!free&&!occupied)continue;
  pixel[i]=occupied?2:1;
  const double mx=transform[0]*x+transform[1]*y+transform[2]*z+transform[3];
  const double my=transform[4]*x+transform[5]*y+transform[6]*z+transform[7];
  const int gx=static_cast<int>(std::floor((mx-ox)/resolution));
  const int gy=static_cast<int>(std::floor((my-oy)/resolution));
  if(gx<0||gx>=width||gy<0||gy>=height)continue;
  if(occupied)++local_occupied[offset+gy*width+gx];else ++local_free[offset+gy*width+gx];
 }
 }
 for(int i=0;i<cells;++i){free_count[i]=0;occupied_count[i]=0;
  for(int t=0;t<threads;++t){free_count[i]+=local_free[t*cells+i];occupied_count[i]+=local_occupied[t*cells+i];}}
 return 0;
}

// Exact separating-axis intersection between an expanded vehicle rectangle and
// each non-free grid cell. Keeps the complete footprint, unknown veto and margin.
extern "C" int indoor_footprints(const int8_t* cells,int width,int height,double ox,
 double oy,double resolution,const double* xy,const double* yaw,int count,
 double front,double rear,double vehicle_width,double margin,uint8_t* safe){
 if(!cells||!xy||!yaw||!safe||width<1||height<1||resolution<=0||count<0)return -1;
 const double hx=(front+rear)*.5+margin,hy=vehicle_width*.5+margin;
 const double shift=(front-rear)*.5,r=resolution*.5;
 for(int i=0;i<count;++i){
  safe[i]=0;double c=std::cos(yaw[i]),s=std::sin(yaw[i]);
  double cx=xy[2*i]+shift*c,cy=xy[2*i+1]+shift*s;
  if(!std::isfinite(cx)||!std::isfinite(cy)||!std::isfinite(c)||!std::isfinite(s))continue;
  double ax=std::abs(c),ay=std::abs(s),ex=hx*ax+hy*ay,ey=hx*ay+hy*ax;
  int x0=std::floor((cx-ex-ox)/resolution),x1=std::floor((cx+ex-ox)/resolution);
  int y0=std::floor((cy-ey-oy)/resolution),y1=std::floor((cy+ey-oy)/resolution);
  if(x0<0||y0<0||x1>=width||y1>=height)continue;
  bool valid=true;
  for(int y=y0;y<=y1&&valid;++y)for(int x=x0;x<=x1;++x){
   if(cells[y*width+x]==0)continue;
   double dx=ox+(x+.5)*resolution-cx,dy=oy+(y+.5)*resolution-cy;
   if(std::abs(dx)>ex+r||std::abs(dy)>ey+r)continue;
   if(std::abs(dx*c+dy*s)>hx+r*(ax+ay))continue;
   if(std::abs(-dx*s+dy*c)>hy+r*(ax+ay))continue;
   valid=false;break;
  }
  safe[i]=valid?1:0;
 }
 return 0;
}
extern "C" int indoor_lidar_project(const float* xyz,int count,const double* p,
 const double* T,double ox,double oy,double res,int width,int height,
 double floor_tol,double min_height,double max_height,double max_range,
 int* free_count,int* occupied_count,double* far,double* near){
 if(!xyz||!p||!T||!free_count||!occupied_count||!far||!near||width<1||height<1||width*height>250000||res<=0)return -1;
 for(int i=0;i<width*height;++i){free_count[i]=0;occupied_count[i]=0;}
 for(int i=0;i<720;++i){far[i]=0.;near[i]=INFINITY;}
 double scale=std::sqrt(1+p[0]*p[0]+p[1]*p[1]);
 for(int i=0;i<count;++i){
  double x=xyz[3*i],y=xyz[3*i+1],z=xyz[3*i+2];
  if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z))continue;
  if(x>=-.410&&x<=.470&&y>=-.300&&y<=.300&&z>=-.4615&&z<=.0535)continue;
  double h=(z-p[0]*x-p[1]*y-p[2])/scale;
  bool floor=std::abs(h)<floor_tol,obstacle=h>min_height&&h<max_height;
  if(!floor&&!obstacle)continue;
  double mx=T[0]*x+T[1]*y+T[2]*z+T[3],my=T[4]*x+T[5]*y+T[6]*z+T[7];
  if(std::hypot(x,y)<max_range){
   int gx=std::floor((mx-ox)/res),gy=std::floor((my-oy)/res);
   if(gx>=0&&gx<width&&gy>=0&&gy<height){if(obstacle)++occupied_count[gy*width+gx];else ++free_count[gy*width+gx];}
  }
  double dx=mx-T[3],dy=my-T[7],r=std::hypot(dx,dy);
  if(r>=max_range)continue;
  int sector=static_cast<int>(std::floor((std::atan2(dy,dx)+M_PI)*720/(2*M_PI)))%720;
  if(floor&&r>far[sector])far[sector]=r;
  if(obstacle&&r<near[sector])near[sector]=r;
 }
 return 0;
}
