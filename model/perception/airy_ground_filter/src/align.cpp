#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.h>
#include <unordered_set>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <Eigen/Geometry>
#include <deque>
#include <cstring>
#include <algorithm>
#include <cmath>
#include <stdexcept>

using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Cloud = sensor_msgs::msg::PointCloud2;
using Imu = sensor_msgs::msg::Imu;

class Align:public rclcpp::Node {
  tf2_ros::Buffer buffer{get_clock()};
  tf2_ros::TransformListener listener{buffer,this,true};
  tf2_ros::TransformBroadcaster broadcaster{*this};
  static constexpr double gap=0.08, tau=0.45;
  M mount=M::Identity();
  bool raw;
  double near_m,leaf,radius;
  std::vector<double> box;
  using Clock=std::chrono::steady_clock;
  using Diagnostics=diagnostic_msgs::msg::DiagnosticArray;
  rclcpp::Publisher<Diagnostics>::SharedPtr diag;
  rclcpp::TimerBase::SharedPtr pulse;
  Clock::time_point arrival=Clock::now(),imu_arrival=Clock::now();
  std::string state="STARTING";
  double imu_gap=0;
  void report(){
    Diagnostics a;
    a.header.stamp=now();
    auto& d=a.status.emplace_back();
    d.name="aether/terrain_align";d.hardware_id="terrain";
    d.message=Clock::now()-arrival>=std::chrono::seconds(1)?"NO_CLOUD":state;
    d.level=d.message=="READY"?0:d.message=="STARTING"?1:2;
    auto& v=d.values.emplace_back();v.key="imu_gap_ms";v.value=std::to_string(imu_gap*1000);
    diag->publish(a);
  }
  double sign;
  bool standard(const Cloud& m){
    using F=sensor_msgs::msg::PointField;
    if(m.header.frame_id!="lidar_link" || m.is_bigendian || !m.height || (!raw && m.height!=1) ||
       m.point_step!=26 || uint64_t(m.width)*26>m.row_step ||
       m.data.size()!=uint64_t(m.row_step)*m.height || m.data.size()>UINT32_MAX || m.fields.size()!=6) return false;
    auto has=[&](const char* name,unsigned offset,unsigned type){
      return std::any_of(m.fields.begin(),m.fields.end(),[&](const F& f){
        return f.name==name && f.offset==offset && f.datatype==type && f.count==1;
      });
    };
    return has("x",0,F::FLOAT32) && has("y",4,F::FLOAT32) && has("z",8,F::FLOAT32)
        && has("intensity",12,F::FLOAT32) && has("ring",16,F::UINT16)
        && has("timestamp",18,F::FLOAT64);
  }
  struct Sample {double t; V up;};
  std::deque<Sample> history;
  double last_good=0;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub;
  rclcpp::Publisher<Cloud>::SharedPtr aligned;

  // Track up in lidar coordinates so mount edits do not invalidate IMU history.
  static bool validStamp(const builtin_interfaces::msg::Time& t){
    return t.sec>=0 && t.nanosec<1000000000u && (t.sec!=0 || t.nanosec!=0);
  }
  void imu(const Imu& msg){
    if(!validStamp(msg.header.stamp))return;
    if(msg.header.frame_id!="lidar_link") return;
    double t=rclcpp::Time(msg.header.stamp).seconds();
    auto a=msg.linear_acceleration, w=msg.angular_velocity;
    V accel=V(a.x,a.y,a.z)*sign;
    V gyro=V(w.x,w.y,w.z);
    if(!accel.allFinite() || !gyro.allFinite()) return;
    double dt=history.empty()?0:t-history.back().t;
    if(dt<= -1 || dt>gap) history.clear();
    if(!history.empty() && dt<=0) return;
    bool valid=std::abs(accel.norm()/9.80665-1.)<0.12;
    if(valid) last_good=t;
    else if(history.empty() || t-last_good>0.3) {history.clear();return;}
    V up=accel.normalized();
    if(!history.empty()){
      up=history.back().up;
      if(gyro.norm()>1e-8)
        up=Eigen::AngleAxisd(-gyro.norm()*dt,gyro.normalized())*up;
      if(valid) up=(up+(1-std::exp(-dt/tau))*(accel.normalized()-up)).normalized();
    }
    imu_arrival=Clock::now();imu_gap=dt;
    history.push_back({t,up});
    while(history.size()>2 && history.front().t<t-2.) history.pop_front();
  }
  bool level(double t,M& out){
    if(history.empty() || t<history.front().t-gap || t>history.back().t+gap) return false;
    auto i=std::lower_bound(history.begin(),history.end(),t,
      [](const Sample& s,double time){return s.t<time;});
    V u;
    if(i==history.end()) u=history.back().up;
    else if(i==history.begin()) u=i->up;
    else {
      auto j=i-1;
      u=j->up+(i->up-j->up)*((t-j->t)/(i->t-j->t));
    }
    V z=mount*u.normalized();
    V y=z.cross(V::UnitX());
    if(!z.allFinite() || z.z()<=0 || y.norm()<0.05) return false;
    y.normalize();
    out.row(0)=y.cross(z).transpose(); out.row(1)=y.transpose(); out.row(2)=z.transpose();
    return true;
  }

  void cloud(const Cloud& msg){
    arrival=Clock::now();
    if(!validStamp(msg.header.stamp) || !standard(msg)){
      state="INVALID_LAYOUT";
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Expected lidar_link compact XYZIRT26");
      return;
    }
    geometry_msgs::msg::TransformStamped tf;
    try{
      tf=buffer.lookupTransform("base_link","lidar_link",rclcpp::Time(msg.header.stamp));
    }catch(const tf2::TransformException& e){
      state="NO_TF";
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"%s",e.what());
      return;
    }
    const auto& q=tf.transform.rotation;
    const auto& t=tf.transform.translation;
    mount=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
    M R;
    if(arrival-imu_arrival>std::chrono::milliseconds(300) || !level(rclcpp::Time(msg.header.stamp).seconds(),R)){
      state="NO_IMU";
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"No valid synchronized SI gravity");
      return;
    }
    auto out=std::make_unique<Cloud>();
    out->header=msg.header;out->header.frame_id="terrain_level";
    out->height=1;out->point_step=26;out->fields=msg.fields;
    out->data.reserve(msg.data.size());
    const Eigen::Matrix3f rot=mount.cast<float>(),level_rot=R.cast<float>();
    const Eigen::Vector3f tr=V(t.x,t.y,t.z).cast<float>();
    std::unordered_set<uint64_t> occupied;
    // Only the raw branch owns a crop. Work in body axes before leveling.
    for(size_t row=0;row<msg.height;row++)for(size_t col=0;col<msg.width;col++){
      const auto* record=msg.data.data()+row*msg.row_step+col*26;
      Eigen::Vector3f p;
      std::memcpy(p.data(),record,12);
      if(!p.allFinite())continue;
      p=rot*p+tr;
      if(raw && p.x()>=box[0] && p.y()>=box[1] && p.z()>=box[2] &&
         p.x()<=box[3] && p.y()<=box[4] && p.z()<=box[5])continue;
      p=level_rot*p;
      if(!p.allFinite())continue;
      if(raw){
        double d=std::hypot(p.x(),p.y());
        if(d>radius || std::abs(p.z())>radius)continue;
        if(leaf>0 && d>near_m){
          uint64_t key=0;
          for(int i=0;i<3;i++)key=(key<<21)|uint64_t(std::floor(p[i]/leaf)+1048576);
          if(!occupied.insert(key).second)continue;
        }
      }
      auto off=out->data.size();
      out->data.resize(off+26);
      std::memcpy(out->data.data()+off,p.data(),12);
      std::memcpy(out->data.data()+off+12,record+12,14);
    }
    out->row_step=out->data.size();out->width=out->row_step/26;
    state=out->width?"READY":"EMPTY";
    // Publish the inverse of the coordinate conversion as the TF child pose.
    tf.header.stamp=msg.header.stamp;
    tf.child_frame_id=out->header.frame_id;
    tf.transform.translation=geometry_msgs::msg::Vector3();
    Eigen::Quaterniond inv(R.transpose());
    auto& r=tf.transform.rotation;
    r.x=inv.x();r.y=inv.y();r.z=inv.z();r.w=inv.w();
    broadcaster.sendTransform(tf);
    aligned->publish(std::move(out));
  }
public:
  Align():Node("airy_align"){
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.read_only=true;
    sign=declare_parameter<double>("accel_up_sign",1.,desc);
    if(std::abs(sign)!=1.) throw std::invalid_argument("accel_up_sign must be +/-1");
    auto mode=declare_parameter<std::string>("input_mode","filtered",desc);
    if(mode!="filtered" && mode!="raw")throw std::invalid_argument("input_mode");
    raw=mode=="raw";
    box=declare_parameter<std::vector<double>>("raw_box",std::vector<double>{},desc);
    radius=declare_parameter<double>("raw_max_m",6.5,desc);
    near_m=declare_parameter<double>("near_m",2.5,desc);
    leaf=declare_parameter<double>("far_leaf_m",.05,desc);
    if(raw && (!(radius>0 && radius<=100 && near_m>=0 && near_m<=radius &&
        (leaf==0 || (leaf>=.001 && leaf<=1))) || box.size()!=6 ||
        !std::all_of(box.begin(),box.end(),[](double v){return std::isfinite(v);}) ||
        box[0]>=box[3] || box[1]>=box[4] || box[2]>=box[5]))
      throw std::invalid_argument("Invalid raw crop or voxel configuration");
    // Compare inclusive limits at the same precision as body-frame XYZ.
    if(raw)for(auto& limit:box)limit=static_cast<float>(limit);
    diag=create_publisher<Diagnostics>("/diagnostics",10);
    pulse=create_wall_timer(std::chrono::milliseconds(150),[this]{report();});
    RCLCPP_INFO(get_logger(),"Terrain source: %s",mode.c_str());
    auto qos=rclcpp::SensorDataQoS();
    aligned=create_publisher<Cloud>("/perception/points_aligned",qos);
    imu_sub=create_subscription<Imu>("/lidar/imu",rclcpp::SensorDataQoS().keep_last(100),[this](const Imu& m){imu(m);});
    cloud_sub=create_subscription<Cloud>(raw?"/lidar/points_raw":"/lidar/points_filtered",qos,[this](const Cloud& m){cloud(m);});
  }
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Align>());
  rclcpp::shutdown();
}
