#pragma once

#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// Suppress clearing rays behind current hits, relative to Nav2's lidar origin.
// Separate best-effort mark/clear topics can arrive in either order.
inline void mask_occluded(Cloud& rays,const Cloud& marks,tf2_ros::Buffer& buffer){
  if(rays.data.empty() || marks.data.empty())return;
  geometry_msgs::msg::TransformStamped tf;
  try{
    tf=buffer.lookupTransform(rays.header.frame_id,"lidar_link",
      rclcpp::Time(rays.header.stamp),rclcpp::Duration::from_seconds(.02));
  }catch(const tf2::TransformException&){
    rays.data.clear();
    return;
  }
  const auto& origin=tf.transform.translation;
  constexpr int sectors=1440;
  std::array<double,sectors> nearest;
  nearest.fill(INFINITY);
  auto polar=[&](const uint8_t* ptr){
    P p;std::memcpy(&p,ptr,12);
    const double x=p.x-origin.x,y=p.y-origin.y;
    const int bin=int(std::floor(std::atan2(y,x)*sectors/(360*rad)));
    return std::make_pair((bin+sectors)%sectors,std::hypot(x,y));
  };
  for(size_t i=0;i<marks.data.size();i+=marks.point_step){
    auto [bin,d]=polar(marks.data.data()+i);
    // Guard half a 5 cm cell on either side, including across the angle wrap.
    const int radius=int(std::ceil(std::atan2(.025,d)*sectors/(360*rad)));
    for(int j=-radius;j<=radius;++j){
      auto& limit=nearest[(bin+j+sectors)%sectors];
      limit=std::min(limit,d);
    }
  }
  size_t used=0;
  for(size_t i=0;i<rays.data.size();i+=rays.point_step){
    auto [bin,d]=polar(rays.data.data()+i);
    if(d+.025>=nearest[bin])continue;
    if(used!=i)std::memmove(rays.data.data()+used,rays.data.data()+i,rays.point_step);
    used+=rays.point_step;
  }
  rays.data.resize(used);
}
