#pragma once
#include <cstring>
// Audited little-endian MID360 fields. Times in ns through the last subtraction.
namespace replay {
using NS=long double;
static NS previous=0;
static deque<double> ends;
static size_t imus=0;
static std::ofstream sample;
struct Frame {
  PointCloudXYZI &points;
  NS start,end;
  Frame(PointCloudXYZI &cloud,NS header):points(cloud),start(std::max(header,previous)),end(start){
    if(start-header>1000000 || p_pre->point_filter_num<=0)throw std::runtime_error("scan overlap or filter");
  }
  void add(size_t i, NS t,float x,float y,float z,float reflectivity) {
    if(!std::isfinite(t) || t-start>200000000 || start-t>1000000)throw std::runtime_error("invalid point time");
    if(t<start)return;
    end=std::max(end,t);
    if(i%p_pre->point_filter_num || x*x+y*y+z*z<=p_pre->blind*p_pre->blind)return;
    if(!std::isfinite(x+y+z+reflectivity))throw std::runtime_error("invalid point");
    PointType p{};p.x=x;p.y=y;p.z=z;p.intensity=reflectivity;p.curvature=(t-start)*1e-6L;
    points.push_back(p);
  }
  void finish(){
    if(points.empty() || end<=start)throw std::runtime_error("empty frame");
    time_buffer.push_back(double(start)*1e-9);
    ends.push_back(double(end)*1e-9);
    previous=end;
  }
};
inline void load(const sensor_msgs::msg::PointCloud2 &m,PointCloudXYZI &cloud) {
  const std::string names[]={"x","y","z","intensity","timestamp"};
  const unsigned offsets[]={0,4,8,12,18};
  for(int k=0;k<5;k++) {
    bool hit=false;
    for(auto &f:m.fields)if(f.name==names[k] && f.offset==offsets[k] && f.count==1 && f.datatype==(k==4?8:7))hit=true;
    if(!hit)throw std::runtime_error("unexpected point field");
  }
  if(m.is_bigendian || m.point_step<26 || m.row_step<m.point_step*m.width ||
      m.data.size()!=size_t(m.row_step)*m.height)throw std::runtime_error("point layout");
  Frame f(cloud,double(rclcpp::Time(m.header.stamp).nanoseconds()));
  for(size_t r=0;r<m.height;r++)for(size_t i=0;i<m.width;i++){
    auto p=m.data.data()+r*m.row_step+i*m.point_step;
    double t;float a[4];std::memcpy(&t,p+18,8);std::memcpy(a,p,16);
    f.add(r*m.width+i,t,a[0],a[1],a[2],a[3]);
  }
  f.finish();
}
inline void load(const livox_ros_driver2::msg::CustomMsg &m,PointCloudXYZI &cloud) {
  NS base=rclcpp::Time(m.header.stamp).nanoseconds();
  Frame f(cloud,base);
  if(m.points.size()!=m.point_num)throw std::runtime_error("point count");
  size_t i=0;for(auto &p:m.points)f.add(i++,base+p.offset_time,p.x,p.y,p.z,p.reflectivity);
  f.finish();
}
}
