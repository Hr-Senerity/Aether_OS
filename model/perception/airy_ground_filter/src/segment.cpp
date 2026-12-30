#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <array>
#include <queue>
#include <map>
#include <random>
#include <visualization_msgs/msg/marker.hpp>
#include <cstdio>
using Marker=visualization_msgs::msg::Marker;

using Cloud=sensor_msgs::msg::PointCloud2;
using Params=std::map<std::string,double>;
constexpr double rad=3.141592653589793/180;
enum Label {GROUND,RAMP,OBSTACLE,UNKNOWN,STEEP,STEP,DOWN,STEEP_DOWN,DROP};
struct P {float x,y,z;};
#include "curb.hpp"
#include "nav_clear.hpp"
struct Cell {
  std::vector<int> ids;
  P low{};
  double a=0,b=0,h=0,x=0,y=0;
  bool fit=false,connected=false,steep=false,edge=false;
  double at(double u,double v)const{return h+a*(u-x)+b*(v-y);}
};

// Least squares centered on the local support, restricted to non-collinear samples.
bool plane(Cell& c,const std::vector<P>& v,double err,double min_ratio=.012){
  if(v.size()<4) return false;
  double x=0,y=0,z=0;
  for(auto p:v){x+=p.x;y+=p.y;z+=p.z;}
  x/=v.size();y/=v.size();z/=v.size();
  double xx=0,xy=0,yy=0,xz=0,yz=0;
  for(auto p:v){
    double u=p.x-x,w=p.y-y;
    xx+=u*u;xy+=u*w;yy+=w*w;xz+=u*(p.z-z);yz+=w*(p.z-z);
  }
  double det=xx*yy-xy*xy;
  if(det<1e-12 || det<min_ratio*(xx+yy)*(xx+yy))return false;
  c.a=(xz*yy-yz*xy)/det;c.b=(yz*xx-xz*xy)/det;
  c.h=z+c.a*(c.x-x)+c.b*(c.y-y);
  double ss=0;
  for(auto p:v){double d=p.z-c.at(p.x,p.y);ss+=d*d;}
  return ss<=err*err*v.size();
}

// Optional tabletop mode: recover a small inclined patch spanning mixed grid cells.
// Bound the fit to observed support. Never extrapolate across the entire ROI.
struct Patch {
  Cell model;
  // Dense local support in 2 cm bins. Grow from a well-supported bin; no synthetic points.
  static constexpr int N=102;
  std::array<int,N*N> hits{};
  std::array<bool,N*N> linked{};
  int bin(P p) const {return int(p.x*50)*N+int((p.y+1)*50);}
  bool supported(P p)const{
    if(p.x<0 || p.x>=1 || std::abs(p.y)>=1)return false;
    return linked[bin(p)];
  }
  double xmin=1e6,xmax=-1e6,ymin=1e6,ymax=-1e6;
  bool contains(P p)const{
    return p.x>=xmin && p.x<=xmax && p.y>=ymin && p.y<=ymax;
  }
  void find(const std::vector<P>& pts,double base,double range,double eps,
            double ramp,double slope,double cross,double seed,double toe,bool shallow=false){
    std::vector<P> v;
    for(auto p:pts)if(p.x>=0 && p.x<range && std::abs(p.y)<range &&
        p.z>base+2.5*eps && p.z<base+range*slope)v.push_back(p);
    if(v.size()<120)return;
    std::mt19937 rng(4);
    double best=0;
    for(int i=0;i<320;i++){
      P p=v[rng()%v.size()],q=v[rng()%v.size()],r=v[rng()%v.size()];
      double x=q.x-p.x,y=q.y-p.y,z=q.z-p.z,u=r.x-p.x,w=r.y-p.y,t=r.z-p.z;
      double det=x*w-u*y;
      if(std::abs(det)<0.001)continue;
      Cell m;
      m.a=(z*w-y*t)/det;m.b=(x*t-u*z)/det;m.h=p.z-m.a*p.x-m.b*p.y;
      double grad=std::hypot(m.a,m.b);
      if(grad<ramp || grad>slope || std::abs(m.b)>cross ||
         (shallow ? std::abs(m.h-base)>seed : (m.h>base+seed || m.h+range*std::abs(m.a)<base-seed)))continue;
      double score=0;
      for(size_t j=0;j<v.size();j+=3)
        score+=std::max(0.,eps-std::abs(v[j].z-m.at(v[j].x,v[j].y)));
      if(score>best){model=m;best=score;}
    }
    if(!best)return;
    std::vector<P> in;
    for(int i=0;i<4;i++){
      in.clear();
      for(P p:v)if(std::abs(p.z-model.at(p.x,p.y))<eps)in.push_back(p);
      if(in.size()<120 || !plane(model,in,eps))return;
    }
    double grad=std::hypot(model.a,model.b);
    if(grad<ramp || grad>slope || std::abs(model.b)>cross ||
       (shallow ? std::abs(model.h-base)>seed : (model.h>base+seed || model.h+range*std::abs(model.a)<base-seed)))return;
    for(P p:in){
      xmin=std::min<double>(xmin,p.x);xmax=std::max<double>(xmax,p.x);
      ymin=std::min<double>(ymin,p.y);ymax=std::max<double>(ymax,p.y);
    }
    if(xmax-xmin<.10 || ymax-ymin<.06){xmin=1e6;return;}
    if(shallow){
      xmin-=eps;xmax+=eps;ymin-=eps;ymax+=eps;
      return;
    }
    int root=0;
    for(auto p:pts){
      if(p.x<0 || p.x>=range || std::abs(p.y)>=range)continue;
      double d=p.z-model.at(p.x,p.y);
      if(p.z<base-eps || d>1.7*eps || d< -toe)continue;
      int j=bin(p);
      if(++hits[j]>hits[root])root=j;
    }
    std::queue<int> q;
    if(hits[root]>=3){linked[root]=true;q.push(root);}
    double low=range,high=0;
    while(!q.empty()){
      int j=q.front();q.pop();
      double x=(j/N+.5)/50.;
      low=std::min(low,x);high=std::max(high,x);
      for(int a=-1;a<=1;a++)for(int b=-1;b<=1;b++){
        int k=j+a*N+b;
        if(k>=0 && k<N*N && std::abs(k%N-j%N)<=1 && hits[k]>=2 && !linked[k]){
          linked[k]=true;q.push(k);
        }
      }
    }
    if(high-low<.08){xmin=1e6;linked.fill(false);return;}
    xmin=low-.02;xmax=high+.02;ymin-=.03;ymax+=.03;
  }
};

#include "descent.hpp"

// Height differences against a static reference cloud in the same stabilized
// coordinates. Only refines displayed depth, never the risk decision.
static double referenceDepth(const std::vector<P>& pts,const std::vector<double>& zero,
                             double measuredZ){
  std::vector<double> bins[8],raw,diffs;
  for(auto p:pts){
    if(p.x<.35 || p.x>=.55 || std::abs(p.y)>=.10 || std::abs(p.z-measuredZ)>.032)continue;
    int col=std::clamp(int((p.x-.35)/.05),0,3);
    bins[2*col+(p.y>=0)].push_back(-p.z);
  }
  double value[8]={};
  for(int i=0;i<8;i++)if(bins[i].size()>=5){
    value[i]=Descent::median(bins[i]);raw.push_back(value[i]);
  }
  auto middle=[](std::vector<double>& v){
    std::sort(v.begin(),v.end());
    return (v[v.size()/2]+v[(v.size()-1)/2])*.5;
  };
  if(raw.size()<3)return NAN;
  double center=middle(raw);
  for(int i=0;i<8;i++)if(bins[i].size()>=5 && std::abs(value[i]-center)<=.013)
    diffs.push_back(value[i]-zero[i]);
  if(diffs.size()<3)return NAN;
  double depth=middle(diffs);
  int consistent=0;
  for(double d:diffs)if(std::abs(d-depth)<=.012)consistent++;
  return consistent>=3 && consistent*2>int(diffs.size()) && depth>0 ? depth : NAN;
}
class Segment: public rclcpp::Node {
  tf2_ros::Buffer nav_tf{get_clock()};
  tf2_ros::TransformListener nav_listener{nav_tf,this,true};
  CurbDetector curb;
  double marker_time=-1,marker_grade=0;
  double shelf_time=-1,shelf_end=0;
  double last_frame=-1;
  std::string last_frame_id;
  bool sensor_origin=false;
  void resetHistory(){
    curb.clear();shelf_time=marker_time=-1;marker_grade=0;shelf_end=0;
  }
  std::vector<double> zero;
  Descent::Edge shelf{};
  Params cfg{
    {"lidar_height_m",0.0},{"blind_range_m",.24},
    {"drop_uncertainty_m",0.0},{"shelf_range_m",.35},
    {"shelf_hold_s",.32},
    {"reference_height_m",0.0},
    {"drop_min_m",0.05},
    {"grade_tau_s",0.55},
    {"drop_range_m",2.5},
    {"profile_half_width_m",0.15},
    {"step_min_m",0.05},
    {"step_max_m",0.18},
    {"step_range_m",2.5},
    {"step_width_m",0.30},
    {"step_bridge_ratio",0.48},
    {"step_hold_s",0.32},
    {"cell_m",0.15},
    {"x_min_m",0},
    {"x_max_m",6},
    {"half_width_m",2.1},
    {"z_min_m",-2.5},
    {"z_max_m",2.5},
    {"ground_z_m",0.0},
    {"seed_radius_m",0.85},
    {"seed_tolerance_m",0.043},
    {"ground_dist_thresh_m",0.025},
    {"obstacle_height_m",0.05},
    {"max_join_m",0.032},
    {"ramp_deg",5},
    {"max_slope_deg",20},
    {"max_cross_deg",12},
    {"fit_error_m",0.014},
    {"low_fraction",0.12},
    {"min_points",5},
    {"steep_limit_deg",40},
    {"toe_tolerance_m",0.018},
    {"marker_height_m",0.045},
    {"bench_range_m",0},
    {"bench_fit_m",0.007},
    {"bench_object_m",0.014},
  };
  OnSetParametersCallbackHandle::SharedPtr handle;
  rclcpp::Subscription<Cloud>::SharedPtr input;
  std::array<rclcpp::Publisher<Cloud>::SharedPtr,10> pubs;
  rclcpp::Publisher<Marker>::SharedPtr markers;
  bool valid(Params v){
    if(!std::isfinite(v["ground_z_m"]) || std::abs(v["ground_z_m"])>100 ||
       sensor_origin!=(v["lidar_height_m"]>0))return false;
    if(!(v["reference_height_m"]>=0 && v["reference_height_m"]<=2))return false;
    if(!(v["shelf_hold_s"]>=0 && v["shelf_hold_s"]<=.5))return false;
    if(!(v["drop_uncertainty_m"]>=0 && v["drop_uncertainty_m"]<=.02 &&
         v["drop_uncertainty_m"]<v["drop_min_m"] && v["shelf_range_m"]>=0 && v["shelf_range_m"]<=2))return false;
    if(!(v["lidar_height_m"]>=0 && v["lidar_height_m"]<=2 && v["blind_range_m"]>=0 && v["blind_range_m"]<=2))return false;
    if(v["lidar_height_m"]>0)v["ground_z_m"]=-v["lidar_height_m"];
    for(auto &kv:v) if(!std::isfinite(kv.second)||std::abs(kv.second)>100)return false;
    return v["grade_tau_s"]>=0 && v["grade_tau_s"]<=2 &&
      v["drop_min_m"]>=.03 && v["drop_min_m"]<=.50 && v["drop_range_m"]>=0 &&
      v["drop_range_m"]<=6 && v["profile_half_width_m"]>=.05 && v["profile_half_width_m"]<=1 &&
      v["step_min_m"]>=.035 && v["step_max_m"]>v["step_min_m"] && v["step_max_m"]<=.45 &&
      v["step_range_m"]>=0 && v["step_range_m"]<=10 && v["step_width_m"]>=.10 && v["step_width_m"]<=1 &&
      v["step_bridge_ratio"]>0 && v["step_hold_s"]>=0 && v["step_hold_s"]<=1 &&
      v["steep_limit_deg"]>v["max_slope_deg"] && v["steep_limit_deg"]<75 &&
      v["toe_tolerance_m"]>0 && v["toe_tolerance_m"]<v["obstacle_height_m"] && v["marker_height_m"]>0 &&
      v["bench_range_m"]>=0 && v["bench_range_m"]<=1 &&
      v["bench_fit_m"]>0 && v["bench_object_m"]>1.4*v["bench_fit_m"] &&
      v["cell_m"]>=.05 && v["cell_m"]<=1 && v["x_min_m"]<v["x_max_m"] &&
      v["half_width_m"]>0 && (v["x_max_m"]-v["x_min_m"])*2*v["half_width_m"]<100000*v["cell_m"]*v["cell_m"] &&
      v["z_min_m"]<v["ground_z_m"] && v["ground_z_m"]<v["z_max_m"] &&
      v["seed_radius_m"]>0 && v["seed_tolerance_m"]>0 && v["ground_dist_thresh_m"]>0 &&
      v["ground_dist_thresh_m"]<v["obstacle_height_m"] && v["max_join_m"]>0 &&
      v["max_join_m"]<v["obstacle_height_m"] && v["ramp_deg"]>0 &&
      v["ramp_deg"]<v["max_slope_deg"] && v["max_slope_deg"]<75 &&
      v["max_cross_deg"]>0 && v["max_cross_deg"]<75 && v["fit_error_m"]>0 &&
      v["low_fraction"]>=0 && v["low_fraction"]<.5 && v["min_points"]>=3 &&
      std::floor(v["min_points"])==v["min_points"];
  }
  using Diagnostics=diagnostic_msgs::msg::DiagnosticArray;
  using Clock=std::chrono::steady_clock;
  rclcpp::Publisher<Cloud>::SharedPtr hazards, traversable, nav_marks, grid_marks, nav_clear;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics;
  rclcpp::TimerBase::SharedPtr timer;
  Clock::time_point progress=Clock::now();
  int64_t latest=-1;
  int empty=0,rewind=0;
  int64_t candidate=0;
  size_t total=0,unknown=0;
  double latency=0;
  bool advances(int64_t ns){
    if(ns<=0){rewind=0;return false;}
    if(ns>=latest){rewind=0;return ns>latest;}
    if(!rewind || ns<=candidate)rewind=(latest-ns>=1000000000LL)?1:0;
    else ++rewind;
    candidate=ns;
    if(rewind<3)return false;
    rewind=0;resetHistory();return true;
  }
  void heartbeat(){
    using Status=diagnostic_msgs::msg::DiagnosticStatus;
    Diagnostics a;
    a.header.stamp=now();
    auto& d=a.status.emplace_back();
    d.name="aether/terrain_perception";
    d.hardware_id="terrain";
    if(Clock::now()-progress>=std::chrono::seconds(1)) d.message="STALE";
    else if(latest<0) d.message="STARTING";
    else if(empty>=3) d.message="EMPTY";
    else d.message=empty==0 && unknown<total?"READY":"NOT_READY";
    auto add=[&](auto key,auto value){
      auto& kv=d.values.emplace_back();kv.key=key;kv.value=std::to_string(value);
    };
    add("roi_points",total);add("unknown_points",unknown);
    add("unknown_ratio",total?double(unknown)/total:1.);
    add("processing_ms",latency);add("terrain_valid",d.message=="READY");
    d.level=d.message=="READY"?Status::OK:d.message=="STARTING"?Status::WARN:Status::ERROR;
    diagnostics->publish(a);
  }
  void process(const Cloud& m){
    auto cfg=this->cfg;
    if(cfg["lidar_height_m"]>0)cfg["ground_z_m"]=-cfg["lidar_height_m"];
    auto start=std::chrono::steady_clock::now();
    const bool body=m.header.frame_id=="base_link";
    if((!body && m.header.frame_id!="terrain_level") || m.is_bigendian || m.point_step<12 ||
       size_t(m.row_step)*m.height>m.data.size() || size_t(m.width)*m.point_step>m.row_step){
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Invalid Airy input frame or layout");return;
    }
    for(int i=0;i<3;i++) if(std::none_of(m.fields.begin(),m.fields.end(),[i](const auto& f){
      return f.name==std::string(1,"xyz"[i]) && f.offset==unsigned(i*4) && f.datatype==7 && f.count==1;
    }))return;
    const auto& ts=m.header.stamp;
    if(ts.sec<0 || ts.nanosec>=1000000000u || (ts.sec==0 && ts.nanosec==0))return;
    const auto ns=rclcpp::Time(ts).nanoseconds();
    const bool advanced=advances(ns);
    const double stamp=rclcpp::Time(m.header.stamp).seconds();
    if(stamp<=last_frame || last_frame_id!=m.header.frame_id || stamp-last_frame>.5)resetHistory();
    last_frame=stamp;last_frame_id=m.header.frame_id;
    if(body){
      cfg["reference_height_m"]=0;
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Body-relative terrain only: gravity compensation disabled");
    }
    const double s=cfg["cell_m"], xmin=cfg["x_min_m"], xmax=cfg["x_max_m"], w=cfg["half_width_m"];
    const double zmin=cfg["z_min_m"],zmax=cfg["z_max_m"],base=cfg["ground_z_m"];
    const double tol=cfg["ground_dist_thresh_m"],step=cfg["obstacle_height_m"],join=cfg["max_join_m"];
    const double slope=tan(cfg["max_slope_deg"]*rad),cross=tan(cfg["max_cross_deg"]*rad);
    const double ramp=tan(cfg["ramp_deg"]*rad),err=cfg["fit_error_m"];
    const double steep_limit=tan(cfg["steep_limit_deg"]*rad),toe=cfg["toe_tolerance_m"];
    int nx=ceil((xmax-xmin)/s),ny=ceil(2*w/s);
    std::vector<Cell> cells(nx*ny);
    std::vector<bool> steep_fit(nx*ny);
    std::vector<P> pts;
    std::vector<const uint8_t*> raw;
    Cloud marks;
    marks.header=m.header;marks.fields=m.fields;marks.point_step=m.point_step;marks.height=1;
    Cloud rays=marks,grid=marks;
    const bool send_grid=grid_marks->get_subscription_count()>0;
    const bool send_rays=nav_clear->get_subscription_count()>0;
    sensor_msgs::msg::PointField kind;
    kind.name="grid_role";kind.offset=grid.point_step++;kind.datatype=2;kind.count=1;
    grid.fields.push_back(kind);
    // A disconnected floor can terminate a clearing ray only across a
    // short gap with a measured near-side floor in the same lateral bin.
    std::map<int,double> near_floor;
    std::vector<const uint8_t*> far_floor;
    // Group only lateral fallback returns into narrow longitudinal strips.
    std::map<int,std::vector<const uint8_t*>> strips;
    const bool nav=nav_marks->get_subscription_count()>0;
    const bool need_marks=nav || send_rays;
    // Keep rear, lateral and unclassified returns within the Track body-height band.
    auto fallback=[&](const P& p,const uint8_t* ptr){
      if(need_marks && std::isfinite(p.x) && std::isfinite(p.y) &&
         p.z>=base+.05 && p.z<=(p.x>0 ? zmax : base+.50)){
        marks.data.insert(marks.data.end(),ptr,ptr+m.point_step);
      }
    };
    pts.reserve(size_t(m.width)*m.height);raw.reserve(pts.capacity());
    for(size_t r=0;r<m.height;r++)for(size_t j=0;j<m.width;j++){
      auto ptr=m.data.data()+r*m.row_step+j*m.point_step;
      P p;std::memcpy(&p,ptr,12);
      if(!(p.x>=xmin && p.x<xmax && p.y>=-w && p.y<w && p.z>=zmin && p.z<=zmax)){
        // Only outside the ROI. Never reinterpret an in-ROI UNKNOWN as ground.
        if(need_marks && p.x>0 && p.x<6 && std::abs(p.y)>=w && std::abs(p.y)<6 &&
           p.z>=zmin && p.z<=zmax){
          strips[int(std::floor(p.y/.10))].push_back(ptr);
          continue;
        }
        fallback(p,ptr);
        if(send_rays && std::isfinite(p.x) && std::isfinite(p.y) &&
           std::abs(p.z-base)<.025 && std::hypot(p.x,p.y)<6)
          rays.data.insert(rays.data.end(),ptr,ptr+m.point_step);
        continue;
      }
      int i=std::min(nx-1,int((p.x-xmin)/s)),k=std::min(ny-1,int((p.y+w)/s));
      cells[i*ny+k].ids.push_back(pts.size());pts.push_back(p);raw.push_back(ptr);
    }
    auto neighbors=[&](int id,auto fn){
      int i=id/ny,k=id%ny;
      for(int a=std::max(0,i-1);a<=std::min(nx-1,i+1);a++)
        for(int b=std::max(0,k-1);b<=std::min(ny-1,k+1);b++)
          if(a*ny+b!=id)fn(a*ny+b);
    };
    // Lower-envelope samples within each patch. Keep individual patch fits at slope breaks.
    for(int id=0;id<nx*ny;id++){
      auto& c=cells[id];
      c.x=xmin+(id/ny+.5)*s;c.y=-w+(id%ny+.5)*s;
      if(c.ids.empty())continue;
      auto mid=c.ids.begin()+int(c.ids.size()*cfg["low_fraction"]);
      std::nth_element(c.ids.begin(),mid,c.ids.end(),[&](int a,int b){return pts[a].z<pts[b].z;});
      c.low=pts[*mid];
      if(c.ids.size()<cfg["min_points"])continue;
      std::array<int,16> bins;bins.fill(-1);
      for(int j:c.ids){
        auto p=pts[j];
        int& ix=bins[4*std::clamp(int(4*(p.x-c.x)/s+2),0,3)+std::clamp(int(4*(p.y-c.y)/s+2),0,3)];
        if(ix<0 || p.z<pts[ix].z)ix=j;
      }
      std::vector<P> v;
      for(int j:bins)if(j>=0)v.push_back(pts[j]);
      // A step inside a cell can mimic a short ramp in least squares.
      // Reject support across near-vertical jumps before region growing.
      for(auto p:v)for(auto q:v){
        double d=std::hypot(p.x-q.x,p.y-q.y);
        // Use the maximum *recognizable* grade for discontinuities. The
        // traversable grade is lower and would reject a continuous steep face.
        double jump=std::abs(p.z-q.z);
        if(jump>=step-1e-6 && jump>slope*d+err){
          // Sparse horizontal sampling can make a vertical step appear
          // shallow. Only exempt a steep span with interior height support.
          const auto between=[&](P r){
            double t=((r.x-p.x)*(q.x-p.x)+(r.y-p.y)*(q.y-p.y))/(d*d);
            double u=(r.z-p.z)/(q.z-p.z);
            return t>.15 && t<.85 && u>.15 && u<.85 &&
                   std::abs(t-u)*jump<=err;
          };
          if(jump>steep_limit*d+1e-6 ||
             std::none_of(v.begin(),v.end(),between))c.edge=true;
        }
      }
      if(c.edge)continue;
      c.fit=plane(c,v,err);
      double grad=std::hypot(c.a,c.b);
      steep_fit[id]=c.fit && grad<=steep_limit && (grad>slope || std::abs(c.b)>cross);
    }
    // Do not seed behind the first observed surface in the same lateral
    // strip. More distant cells must pass the shared-boundary join test.
    std::vector<int> first(ny,-1);
    if(cfg.at("bench_range_m")==0)for(int id=0;id<nx*ny;id++){
      if(first[id%ny]<0 && (cells[id].fit || cells[id].edge))first[id%ny]=id;
    }
    const auto seedAllowed=[&](int id){return first[id%ny]<0 || id<=first[id%ny];};
    std::queue<int> q;
    for(int id=0;id<nx*ny;id++){
      auto& c=cells[id];if(c.ids.empty())continue;
      if(c.edge)continue;
      if(!c.fit){
        std::vector<P> v{c.low};
        neighbors(id,[&](int j){
          auto& n=cells[j];
          if(!n.edge && !n.ids.empty() && std::abs(n.low.z-c.low.z)<join+slope*std::hypot(n.low.x-c.low.x,n.low.y-c.low.y))
            v.push_back(n.low);
        });
        c.fit=plane(c,v,err);
      }
      if(!c.fit || std::abs(c.at(c.low.x,c.low.y)-c.low.z)>tol){c.fit=false;continue;}
      c.steep=std::hypot(c.a,c.b)>slope || std::abs(c.b)>cross;
      if(seedAllowed(id) && !c.steep && std::hypot(c.x,c.y)<cfg["seed_radius_m"] &&
         std::abs(c.at(0,0)-base)<cfg["seed_tolerance_m"] && std::abs(c.h-base)<cfg["seed_tolerance_m"]){
        c.connected=true;q.push(id);
      }
    }
    // On a continuous incline, the first visible patch may already be
    // above the fixed height gate. Require agreement along the gradient,
    // not just repetition along the edge of a step.
    if(cfg["bench_range_m"]==0){
      const double seed=cfg["seed_tolerance_m"];
      for(int id=0;id<nx*ny;id++){
        auto& c=cells[id];
        const double grad=std::hypot(c.a,c.b);
        if(!seedAllowed(id) || c.connected || !c.fit || c.edge || c.steep || grad<ramp ||
           std::hypot(c.x,c.y)>=cfg["seed_radius_m"] ||
           std::abs(c.at(0,0)-base)>=seed)continue;
        neighbors(id,[&](int j){
          auto& n=cells[j];
          if(c.connected || !n.fit || n.edge || n.steep ||
             std::abs(n.at(0,0)-base)>=seed ||
             std::abs((n.x-c.x)*c.a+(n.y-c.y)*c.b)<.55*s*grad ||
             std::hypot(n.a-c.a,n.b-c.b)>.08)return;
          double x=(c.x+n.x)*.5,y=(c.y+n.y)*.5;
          if(std::abs(c.at(x,y)-n.at(x,y))<=join){c.connected=true;q.push(id);}
        });
      }
    }
    // Compare predictions at the shared boundary: centre differences alone
    // would reject a continuous 19 degree incline on a 15 cm grid.
    std::vector<bool> blocked(cells.size(),false);
    if(cfg.at("bench_range_m")==0){
      constexpr double eps=1e-6;
      const auto rise=[](const Cell& a,const Cell& b){
        const double x=(a.x+b.x)*.5,y=(a.y+b.y)*.5;
        return b.at(x,y)-a.at(x,y);
      };
      for(int id=0;id<int(cells.size());++id){
        auto& high=cells[id];
        if(!high.fit)continue;
        // Search only supported, strictly rising paths in the forward
        // half of the 8-neighbour graph, including turns along a row.
        // Three seams bound the search to at most 5+25+125 checks.
        std::array<int,4> path{id};
        const auto stair=[&](auto&& self,int depth,double sum)->bool{
          if(depth==3)return false;
          const int cur=path[depth],row=cur/ny,col=cur%ny;
          for(int x=std::max(0,row-1);x<=row;++x){
            for(int k=std::max(0,col-1);k<=std::min(ny-1,col+1);++k){
              const int j=x*ny+k;
              if(!cells[j].fit || std::find(path.begin(),path.begin()+depth+1,j)
                                     !=path.begin()+depth+1)continue;
              const double d=rise(cells[j],cells[cur]);
              if(!(d>eps))continue;
              // A purely lateral return from a depression to the
              // reference floor is not evidence of a raised curb.
              const bool forward=x<id/ny;
              if((forward || high.h>=base+step-eps) && sum+d>=step-eps &&
                 rise(cells[j],high)>=step-eps)return true;
              path[depth+1]=j;
              if(self(self,depth+1,sum+d))return true;
            }
          }
          return false;
        };
        if(stair(stair,0,0.)){
          blocked[id]=true;
          high.edge=true;
          high.connected=false;
        }
      }
    }
    while(!q.empty()){
      int id=q.front();q.pop();if(blocked[id])continue;
      auto& c=cells[id];
      neighbors(id,[&](int j){
        auto& n=cells[j];if(blocked[j] || n.connected || !n.fit || n.steep)return;
        double x=(n.x+c.x)/2,y=(n.y+c.y)/2;
        if(std::abs(c.at(x,y)-n.at(x,y))>join)return;
        n.connected=true;q.push(j);
      });
    }
    // Adjacent inclined patches must agree at the shared boundary and in gradient.
    std::vector<bool> continuous(nx*ny);
    for(int id=0;id<nx*ny;id++)if(steep_fit[id]){
      auto& c=cells[id];
      neighbors(id,[&](int j){
        if(!steep_fit[j])return;
        auto& n=cells[j];
        double x=(n.x+c.x)/2,y=(n.y+c.y)/2;
        // A curb repeats along its edge but has no support in the uphill direction.
        if(std::abs((n.x-c.x)*c.a+(n.y-c.y)*c.b)>.55*s*std::hypot(c.a,c.b) &&
           std::hypot(n.a-c.a,n.b-c.b)<.14 && std::abs(n.at(x,y)-c.at(x,y))<join)
          continuous[id]=true;
      });
    }
    Descent descent;
    descent.detect(pts,cfg);
    descent.checkBlindZone(pts,cfg);
    descent.checkShelf(pts,cfg);
    // Short bridging only with fresh, spatially spread returns on the same shelf.
    // Never refresh the timestamp from a bridged result or replay stale points.
    if(descent.possible){
      shelf_time=stamp;shelf=descent.edges.front();shelf_end=descent.shelfEnd;
    }else if(shelf_time>=0){
      if(stamp<shelf_time || cfg["shelf_hold_s"]<=0 || stamp-shelf_time>cfg["shelf_hold_s"] ||
         !descent.edges.empty() || (descent.falling && descent.start<shelf_end))shelf_time=-1;
      else{
        int total=0,agree=0;double left=10,right=-10,lo=10,hi=-10;
        for(auto p:pts){
          if(p.x<shelf.x || p.x>=shelf_end || std::abs(p.y)>=cfg["profile_half_width_m"] ||
             p.z>base+.03 || p.z<base-.60)continue;
          total++;
          if(std::abs(p.z-base+shelf.depth)>.008 || base-p.z<cfg["drop_min_m"]-cfg["drop_uncertainty_m"])continue;
          agree++;
          left=std::min<double>(left,p.y);right=std::max<double>(right,p.y);
          lo=std::min<double>(lo,p.x);hi=std::max<double>(hi,p.x);
        }
        if(agree>=30 && agree*2>total && right-left>.05 && hi-lo>.025){
          descent.edges.push_back(shelf);descent.possible=descent.inferred=true;
          descent.shelfEnd=shelf_end;descent.blind=false;
        }else shelf_time=-1;
      }
    }
    double reach=std::min(cfg["blind_range_m"],cfg["drop_range_m"]);
    if(descent.possible)reach=descent.shelfEnd;
    Patch patch;
    double range=cfg["bench_range_m"],eps=cfg["bench_fit_m"],obj=cfg["bench_object_m"];
    // Require rising support inside the forward corridor on low tabletop mounts.
    // Background planes outside the corridor must not become the primary grade.
    bool search=range>0 && !descent.falling;
    std::array<double,20> floorProfile;
    floorProfile.fill(NAN);
    if(search && sensor_origin && !descent.inferred){
      std::array<std::vector<double>,20> strips;
      for(auto p:pts)if(p.x>=0 && p.x<range && std::abs(p.y)<cfg["profile_half_width_m"] &&
          p.z>=base-tol && p.z<base+range*steep_limit)
        strips[std::min(19,int(20*p.x/range))].push_back(p.z);
      int run=0;double first=0,prev=0;
      search=false;
      for(size_t i=0;i<strips.size();i++){
        // Use the lower quartile to avoid fitting the tops of nearby clutter.
        double h=floorProfile[i]=strips[i].size()<5?NAN:CurbDetector::quantile(strips[i],.25);
        if(!std::isfinite(h)){run=0;continue;}
        if(!run || h<prev-eps || h-prev>range/20*steep_limit+eps){first=h;run=0;}
        prev=h;
        // An isolated rise where the tabletop ends can be the background.
        // Require a raised approach before the last two bins as well.
        if(++run>=5 && std::abs(first-base)<=tol && h-first>2.5*eps &&
           h>base+3*eps && floorProfile[i-2]>std::max(first+eps,base+2*eps) &&
           floorProfile[i-1]>std::max(first+eps,base+2*eps))search=true;
      }
    }
    if(descent.inferred && sensor_origin)search=false;
    // A supported tabletop run may recover unknown points, never override
    // a hazard. Demand both longitudinal and lateral support near the base.
    std::array<bool,20> flat{};
    if(sensor_origin && range>0 && !search && !descent.falling && descent.edges.empty()){
      std::array<int,20> left{},right{};
      for(P p:pts)if(p.x>=0 && p.x<range && std::abs(p.y)<cfg["profile_half_width_m"]){
        int k=std::min(19,int(20*p.x/range));
        if(std::abs(p.z-floorProfile[k])<eps)(p.y<0?left:right)[k]++;
      }
      for(int k=0;k<=16;k++){
        double lo=1e6,hi=-1e6;int supported=0,wide=0;
        for(int j=k;j<k+4;j++){
          double h=floorProfile[j];
          if(std::abs(h-base)<tol && left[j]+right[j]>=5){
            supported++;wide+=(left[j]>=3 && right[j]>=3);
            lo=std::min(lo,h);hi=std::max(hi,h);
          }
        }
        if(supported==4 && wide>=1 && hi-lo<1.7*eps &&
           std::abs(floorProfile[k+3]-floorProfile[k])<eps)
          for(int j=k;j<k+4;j++)flat[j]=true;
      }
    }
    if(search)patch.find(pts,base,range,eps,ramp,steep_limit,steep_limit,cfg["seed_tolerance_m"],toe);
    bool over=patch.xmin<range && (std::hypot(patch.model.a,patch.model.b)>slope || std::abs(patch.model.b)>cross);
    if(search && !over){
      patch=Patch{};
      patch.find(pts,base,range,eps,ramp,slope,cross,cfg["seed_tolerance_m"],toe,true);
    }
    double mx=0,my=0,mz=0,deg=0;
    int support=0,best_count=0;
    auto steps=curb.update(pts,cfg,rclcpp::Time(m.header.stamp).seconds());
    std::array<Cloud,10> output;
    int down_count=0;
    bool descending_steep=std::hypot(descent.surface.a,descent.surface.b)>slope ||
                          std::abs(descent.surface.b)>cross;
    for(auto& o:output){o.header=m.header;o.height=1;o.fields=m.fields;o.point_step=m.point_step;}
    auto& rgb=output[9];rgb.fields.clear();rgb.point_step=20;
    for(auto name:{"x","y","z","rgb","slope_deg"}){
      sensor_msgs::msg::PointField f;
      f.name=name;f.offset=rgb.fields.size()*4;f.datatype=7;f.count=1;rgb.fields.push_back(f);
    }
    const bool debug=pubs[9]->get_subscription_count()>0;
    if(debug)rgb.data.reserve(20*pts.size());
    const uint32_t colors[]={0x27db70,0x278bff,0xff4038,0x9399ab,0xff9900,0xbb55ff,0x20efff,0x00b6ae,0xff459f};
    Cloud risk;
    risk.header=m.header;risk.fields=m.fields;risk.point_step=m.point_step;risk.height=1;
    Cloud clear=risk;
    const bool emit_clear=traversable->get_subscription_count()>0;
    risk.data.reserve(pts.size()*m.point_step);
    bool send[9];for(int i=0;i<9;i++)send[i]=pubs[i]->get_subscription_count()>0;
    int counts[9]={};
    for(int id=0;id<nx*ny;id++){
      auto& c=cells[id];if(c.ids.empty())continue;
      const Cell* ref=c.connected?&c:nullptr;
      if(!ref)neighbors(id,[&](int j){
        auto& n=cells[j];
        if(n.connected && (!ref || std::hypot(n.x-c.x,n.y-c.y)<std::hypot(ref->x-c.x,ref->y-c.y)))ref=&n;
      });
      float angle=c.fit?std::atan(c.a)/rad:NAN;
      for(int j:c.ids){
        auto p=pts[j];
        double dz=p.z-(ref?ref->at(p.x,p.y):base);
        Label label=UNKNOWN;
        if(c.connected && std::abs(dz)<=tol) label=std::hypot(c.a,c.b)>=ramp?RAMP:GROUND;
        else if(dz>=step-1e-6 || (c.fit && c.steep && !c.connected))label=OBSTACLE;
        float local_angle=angle;
        if(continuous[id] && std::abs(p.z-c.at(p.x,p.y))<=tol){
          label=STEEP;local_angle=std::atan(c.a)/rad;
        }
        auto edge=std::find_if(steps.begin(),steps.end(),[&](const auto& a){return a.matches(p);});
        bool falling_edge=false,uncertain_edge=false;
        for(const auto& e:descent.edges)if(e.matches(p)){
          if(e.uncertain)uncertain_edge=true;
          else falling_edge=true;
        }
        if(descent.possible){
          const auto& e=descent.edges.front();
          falling_edge=(p.x>=e.x && p.x<reach && std::abs(p.y)<cfg["profile_half_width_m"] &&
            std::abs(p.z-base+e.depth)<.012 && p.z<=base-cfg["drop_min_m"]+cfg["drop_uncertainty_m"]) ||
            std::any_of(descent.edges.begin()+1,descent.edges.end(),[&](const auto& b){return b.matches(p);});
        }else if(descent.inferred)
          falling_edge=p.x>=0 && p.x<reach && std::abs(p.y)<cfg["profile_half_width_m"] &&
            std::abs(p.z-base+descent.edges.front().depth)<.032 && p.z<=base-cfg["drop_min_m"];
        if(falling_edge && !uncertain_edge){
          label=DROP;local_angle=NAN;
        }else if(descent.contains(p)){
          label=descending_steep?STEEP_DOWN:DOWN;
          local_angle=std::atan(descent.surface.a)/rad;
          mx+=p.x;my+=p.y;mz+=p.z;down_count++;
        }else if(edge!=steps.end()){
          label=STEP;local_angle=NAN;
        }else if(range>0 && p.x<range && std::abs(p.y)<range){
          if(patch.contains(p) && (over ? (patch.supported(p) && patch.model.at(p.x,p.y)>base+eps && p.z>base+eps)
                                      : (patch.model.at(p.x,p.y)>base+2*eps && std::abs(p.z-base)>=1.4*eps))){
            double above=p.z-patch.model.at(p.x,p.y);
            local_angle=std::atan(patch.model.a)/rad;
            if(above>=obj)label=OBSTACLE;
            else if(above>=-(over?toe:1.4*eps) && above<=std::min(obj,(over?1.7:1.4)*eps)){
              label=over?STEEP:RAMP;
              mx+=p.x;my+=p.y;mz+=p.z;deg=local_angle;support++;
            }else if(above>0)label=UNKNOWN;
          }else if((label==UNKNOWN || label==RAMP) && p.x>=0){
            int k=std::min(19,int(20*p.x/range));
            if((label==UNKNOWN && !c.edge && ref && std::abs(dz)<tol && std::abs(p.z-base)<1.4*eps) ||
               (flat[k] && std::abs(p.y)<cfg["profile_half_width_m"] &&
                std::abs(p.z-floorProfile[k])<1.7*eps && std::abs(p.z-base)<tol)){
              label=GROUND;local_angle=0;
            }
          }
        }else if(range==0 && (label==STEEP || label==RAMP) && int(c.ids.size())>best_count){
          best_count=c.ids.size();mx=c.x;my=c.y;mz=c.h;deg=local_angle;over=label==STEEP;
        }
        if(local_angle<=-cfg.at("ramp_deg")){
          if(label==RAMP)label=DOWN;
          if(label==STEEP)label=STEEP_DOWN;
        }
        // Ambiguity is not free space. Retain the risk point without
        // claiming a measured cliff or overwriting a positive obstacle.
        if(blocked[id] && label!=STEP && label!=DROP && label!=STEEP_DOWN)label=OBSTACLE;
        if(uncertain_edge && (label==GROUND || label==RAMP || label==DOWN)){
          label=UNKNOWN;local_angle=NAN;
        }
        counts[label]++;
        if(uncertain_edge || label==OBSTACLE || label==STEP || label==STEEP || label==STEEP_DOWN || label==DROP)
        {
          risk.data.insert(risk.data.end(),raw[j],raw[j]+m.point_step);
          if(send_grid){
            grid.data.insert(grid.data.end(),raw[j],raw[j]+m.point_step);
            grid.data.push_back(label==OBSTACLE && !uncertain_edge && !blocked[id]);
          }
          if(need_marks)marks.data.insert(marks.data.end(),raw[j],raw[j]+m.point_step);
        }
        else if(label==UNKNOWN){
            fallback(p,raw[j]);
            // A disconnected flat patch may corroborate the far side of a
            // short sampling gap. It cannot mark or clear any cell by itself.
            if((send_grid || send_rays) && c.fit && !c.edge && !blocked[id] &&
               std::hypot(c.a,c.b)<.05 && std::abs(p.z-base)<.015 &&
               std::abs(c.at(p.x,p.y)-p.z)<.012){
              if(send_grid){
                grid.data.insert(grid.data.end(),raw[j],raw[j]+m.point_step);
                grid.data.push_back(2);
              }
              if(send_rays)far_floor.push_back(raw[j]);
            }
        }else if(label==GROUND || label==RAMP || label==DOWN){
          if(emit_clear)clear.data.insert(clear.data.end(),raw[j],raw[j]+m.point_step);
          // The connected surface can rise or fall well outside the chassis band.
          if(send_rays){
            rays.data.insert(rays.data.end(),raw[j],raw[j]+m.point_step);
            if(std::abs(p.z-base)<.015){
              auto& x=near_floor[int(std::floor(p.y/.05))];
              x=std::max(x,double(p.x));
            }
          }
        }
        auto& o=output[label];
        if(send[label])o.data.insert(o.data.end(),raw[j],raw[j]+m.point_step);
        if(!debug)continue;
        auto off=rgb.data.size();rgb.data.resize(off+20);
        std::memcpy(rgb.data.data()+off,&p,12);
        std::memcpy(rgb.data.data()+off+12,&colors[label],4);
        std::memcpy(rgb.data.data()+off+16,&local_angle,4);
      }
    }
    if(down_count){
      support=down_count;deg=std::atan(descent.surface.a)/rad;over=descending_steep;
      // Smooth display only. No smoothing of obstacle or traversability decisions.
      double now=rclcpp::Time(m.header.stamp).seconds(),dt=now-marker_time;
      if(dt>0 && dt<.6 && cfg["grade_tau_s"]>0 && std::abs(deg-marker_grade)<15 &&
         (std::abs(marker_grade)>cfg["max_slope_deg"])==(std::abs(deg)>cfg["max_slope_deg"]))
        deg=marker_grade+(deg-marker_grade)*(1-std::exp(-dt/cfg["grade_tau_s"]));
      marker_grade=deg;marker_time=now;
    }else marker_time=-1;
    Marker marker;
    marker.header=m.header;marker.ns="terrain";marker.id=0;
    marker.type=Marker::TEXT_VIEW_FACING;
    marker.action=(!descent.falling || down_count>=40) && (support>=120 || down_count>=40 || best_count>0)?Marker::ADD:Marker::DELETE;
    marker.pose.orientation.w=1;
    double count=std::max(1,support);
    marker.pose.position.x=mx/count;marker.pose.position.y=my/count;
    marker.pose.position.z=mz/count+cfg["marker_height_m"];
    marker.scale.z=range>0?.022:.10;
    marker.color.r=over?1:.4;marker.color.g=over?.72:.85;marker.color.b=over?.13:1;marker.color.a=1;
    const char* dir=deg<=-cfg["ramp_deg"]?"DOWN":deg>=cfg["ramp_deg"]?"UP":"CROSS";
    if(deg<0){marker.color.r=.12;marker.color.g=1;marker.color.b=1;}
    char text[64];std::snprintf(text,sizeof(text),"%s%s:%+.1fdeg",over?"STEEP-":"",dir,deg);
    marker.text=text;marker.lifetime=rclcpp::Duration::from_seconds(1.0);
    if(counts[STEP]>0 && !steps.empty()){
      const auto& a=steps.front();
      marker.pose.position.x=(a.front+a.back)*.5;
      marker.pose.position.y=(a.left+a.right)*.5;
      marker.pose.position.z=a.top+cfg["marker_height_m"];
      marker.color.r=.85;marker.color.g=.5;marker.color.b=1;
      marker.action=Marker::ADD;
      std::snprintf(text,sizeof(text),"STEP:%.1fcm",100*(a.top-a.base));
      marker.text=text;
    }
    double displayDepth=NAN;
    if(counts[DROP] && !descent.edges.empty()){
      const auto& e=descent.edges.front();
      bool enabled=descent.inferred && zero.size()==8 && cfg["reference_height_m"]>0 &&
        std::abs(cfg["reference_height_m"]-cfg["lidar_height_m"])<1e-6;
      if(enabled)displayDepth=referenceDepth(pts,zero,e.z-e.depth);
      bool calibrated=std::isfinite(displayDepth);
      if(!calibrated)displayDepth=e.depth;
      marker.pose.position.x=e.x;marker.pose.position.y=e.y;
      marker.pose.position.z=e.z+cfg["marker_height_m"];
      marker.color.r=1;marker.color.g=.28;marker.color.b=.62;
      marker.action=Marker::ADD;
      std::snprintf(text,sizeof(text),"%s%s%.1fcm",descent.possible?"DROP?":descent.inferred?"DROP":"DROP:",
        calibrated?"-CAL~":enabled?"-RAW~":descent.inferred?"~":"",100*displayDepth);
      marker.text=text;
    }
    Marker zone=marker;
    zone.ns="risk";zone.type=Marker::CUBE;zone.text.clear();
    zone.action=Marker::DELETE;
    if(counts[DROP] || descent.blind){
      zone.action=Marker::ADD;
      zone.color.a=.29;
      zone.scale.z=.008;
      if(counts[DROP]){
        const auto& e=descent.edges.front();
        zone.pose.position.x=descent.inferred?reach*.5:e.x;
        zone.pose.position.y=descent.inferred?0:e.y;
        zone.pose.position.z=e.z-displayDepth*.5;
        zone.scale.x=descent.inferred?reach:e.dx;
        zone.scale.y=descent.inferred?2*cfg["profile_half_width_m"]:2*e.dy;
        zone.scale.z=displayDepth;
        if(descent.inferred){
          marker.pose.position.x=reach*.5;marker.pose.position.y=0;
          marker.pose.position.z=base+.04;
        }
      }else{
        zone.pose.position.x=reach*.5;zone.pose.position.y=0;zone.pose.position.z=base;
        zone.scale.x=reach;zone.scale.y=2*cfg["profile_half_width_m"];
        zone.color.r=.95;zone.color.g=.8;zone.color.b=.2;
        if(!counts[STEP] && marker.action==Marker::DELETE){
          marker.action=Marker::ADD;marker.text="UNKNOWN";marker.pose.position=zone.pose.position;
          marker.pose.position.z+=.04;marker.color=zone.color;marker.color.a=1;
        }
      }
    }
    if(zones->get_subscription_count())zones->publish(zone);
    if(body && marker.action==Marker::ADD)marker.text="BODY/"+marker.text;
    if(markers->get_subscription_count())markers->publish(marker);
    Marker arrow=marker;
    arrow.ns="grade_arrow";arrow.type=Marker::ARROW;
    if(marker.text=="UNKNOWN" || counts[DROP] || counts[STEP] || std::abs(deg)<cfg["ramp_deg"])arrow.action=Marker::DELETE;
    arrow.pose.position.z-=cfg["marker_height_m"]*.55;
    arrow.pose.orientation.y=-std::sin(deg*rad*.5);
    arrow.pose.orientation.w=std::cos(deg*rad*.5);
    arrow.scale.x=range>0?.065:.25;
    arrow.scale.y=arrow.scale.z=arrow.scale.x*.15;
    if(directions->get_subscription_count())directions->publish(arrow);
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,"ROI=%zu ground=%d ramp=%d obstacle=%d unknown=%d steep=%d step=%d down=%d steep_down=%d drop=%d %s compute=%.2fms",
      pts.size(),counts[0],counts[1],counts[2],counts[3],counts[4],counts[5],counts[6],counts[7],counts[8],marker.action==Marker::ADD?text:"none",ms);
    for(int i=0;i<10;i++){
      auto& o=output[i];o.row_step=o.data.size();o.width=o.row_step/o.point_step;
      if(i==9?debug:send[i])pubs[i]->publish(o);
    }
    risk.row_step=risk.data.size();risk.width=risk.row_step/risk.point_step;
    // Fit lateral strips independently. Use a 2D plane when adjacent strips
    // support a cross grade, otherwise require a supported longitudinal slope.
    using Bins=std::array<const uint8_t*,120>;
    std::map<int,Bins> minima;
    auto xyz=[](const uint8_t* ptr){P p;std::memcpy(&p,ptr,12);return p;};
    for(const auto& [key,points]:strips){
      auto& bins=minima[key];
      for(auto ptr:points){
        auto p=xyz(ptr);
        auto& low=bins[int(p.x*20.)];
        if(!low || p.z<xyz(low).z)low=ptr;
      }
    }
    for(const auto& [key,points]:strips){
      const auto& bins=minima.at(key);
      std::array<bool,120> road{};
      for(int i=0;i<120;){
        if(!bins[i]){++i;continue;}
        const int begin=i;
        while(i<120 && bins[i])++i;
        if(i-begin<10)continue;
        std::vector<P> samples;
        for(int k=key-1;k<=key+1;++k){
          auto row=minima.find(k);
          if(row==minima.end())continue;
          for(int j=begin;j<i;++j)if(row->second[j])samples.push_back(xyz(row->second[j]));
        }
        Cell fit;
        if(!plane(fit,samples,.012,.0001)){
          // A single narrow strip cannot establish a transverse grade.
          if(samples.size()!=size_t(i-begin))continue;
          double x=0,z=0,xx=0,xz=0;
          for(auto p:samples){x+=p.x;z+=p.z;xx+=p.x*p.x;xz+=p.x*p.z;}
          const double n=samples.size(),den=n*xx-x*x;
          if(den<1e-6)continue;
          fit.a=(n*xz-x*z)/den;fit.b=0;fit.h=(z-fit.a*x)/n;
        }
        const double grade=std::hypot(fit.a,fit.b);
        if(grade<ramp || grade>slope || std::abs(fit.b)>cross ||
           std::abs(fit.at(0,0)-base)>cfg["seed_tolerance_m"])continue;
        if(std::any_of(samples.begin(),samples.end(),[&](P p){
          return std::abs(p.z-fit.at(p.x,p.y))>.012;
        }))continue;
        std::fill(road.begin()+begin,road.begin()+i,true);
      }
      for(auto ptr:points){
        auto p=xyz(ptr);
        const int j=int(p.x*20.);
        if(road[j] && p.z-xyz(bins[j]).z>.02){
          // Above a descending road can still be below the robot origin.
          marks.data.insert(marks.data.end(),ptr,ptr+m.point_step);
        }else if(road[j]){
          if(send_rays && std::hypot(p.x,p.y)<6)
            rays.data.insert(rays.data.end(),ptr,ptr+m.point_step);
        }else{
          fallback(p,ptr);
          if(send_rays && std::abs(p.z-base)<.025 && std::hypot(p.x,p.y)<6)
            rays.data.insert(rays.data.end(),ptr,ptr+m.point_step);
        }
      }
    }
    hazards->publish(risk);
    if(send_grid){
      grid.row_step=grid.data.size();grid.width=grid.row_step/grid.point_step;
      grid_marks->publish(grid);
    }
    if(send_rays){
      for(auto ptr:far_floor){
        P p;std::memcpy(&p,ptr,12);
        auto it=near_floor.find(int(std::floor(p.y/.05)));
        if(it!=near_floor.end() && p.x>it->second && p.x-it->second<=.201)
          rays.data.insert(rays.data.end(),ptr,ptr+m.point_step);
      }
      mask_occluded(rays,marks,nav_tf);
      rays.row_step=rays.data.size();rays.width=rays.row_step/rays.point_step;
      nav_clear->publish(rays);
    }
    if(nav){
      marks.row_step=marks.data.size();marks.width=marks.row_step/marks.point_step;
      nav_marks->publish(marks);
    }
    if(emit_clear){
      clear.row_step=clear.data.size();clear.width=clear.row_step/clear.point_step;
      traversable->publish(clear);
    }
    if(advanced){
      total=pts.size();unknown=counts[UNKNOWN];latency=ms;
      latest=ns;progress=Clock::now();
      empty=pts.empty()?std::min(3,empty+1):0;
    }
  }
public:
  rclcpp::Publisher<Marker>::SharedPtr directions,zones;
  Segment():Node("airy_segment"){
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.read_only=true;
    zero=declare_parameter<std::vector<double>>("reference_floor_m",std::vector<double>{},desc);
    if(!zero.empty() && (zero.size()!=8 || std::any_of(zero.begin(),zero.end(),
        [](double z){return !(z>0 && z<2); })))throw std::invalid_argument("Expected eight positive floor depths");
    const auto mode=declare_parameter<std::string>("ground_reference_mode","base_link",desc);
    if(mode!="base_link" && mode!="sensor_origin")throw std::invalid_argument("Unknown ground_reference_mode");
    sensor_origin=mode=="sensor_origin";
    for(auto& kv:cfg)kv.second=declare_parameter<double>(kv.first,kv.second);
    if(!valid(cfg))throw std::invalid_argument("Invalid terrain parameters");
    handle=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps){
      auto next=cfg;
      rcl_interfaces::msg::SetParametersResult r;
      for(auto& p:ps)if(next.count(p.get_name())){
        if(p.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE ||
           (sensor_origin && p.get_name()=="ground_z_m") ||
           (!sensor_origin && p.get_name()=="lidar_height_m")){
          r.successful=false;r.reason="Expected double and active ground reference";return r;
        }
        next[p.get_name()]=p.as_double();
      }
      r.successful=valid(next);
      if(r.successful){cfg=next;resetHistory();}else r.reason="Check reference mode, ROI, ground tolerance, slope or join thresholds";
      return r;
    });
    auto qos=rclcpp::SensorDataQoS().keep_last(2);
    grid_marks=create_publisher<Cloud>("/perception/grid_marks",rclcpp::SensorDataQoS());
    nav_clear=create_publisher<Cloud>("/perception/nav_clear",rclcpp::SensorDataQoS());
    nav_marks=create_publisher<Cloud>("/perception/nav_marks",rclcpp::SensorDataQoS());
    traversable=create_publisher<Cloud>("/perception/traversable_points",rclcpp::SensorDataQoS());
    hazards=create_publisher<Cloud>("/perception/obstacle_points",rclcpp::SensorDataQoS());
    diagnostics=create_publisher<Diagnostics>("/diagnostics",10);
    timer=create_wall_timer(std::chrono::milliseconds(150),[this]{heartbeat();});
    int i=0;
    for(auto name:{"ground_points","ramp_points","object_points","unknown_points","steep_points","step_points","down_points","steep_down_points","drop_points","debug_points"})
      pubs[i++]=create_publisher<Cloud>(std::string("/perception/")+name,qos);
    markers=create_publisher<Marker>("/perception/slope_marker",2);
    zones=create_publisher<Marker>("/perception/risk_zone",2);
    directions=create_publisher<Marker>("/perception/grade_arrow",2);
    input=create_subscription<Cloud>("/perception/points_aligned",qos,[this](Cloud::ConstSharedPtr m){process(*m);});
  }
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Segment>());rclcpp::shutdown();
}
