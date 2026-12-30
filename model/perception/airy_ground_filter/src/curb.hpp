#pragma once
// Forward-facing positive steps. Work in stabilized coordinates, using measured support only.
struct CurbDetector {
  struct Track {
    double left,right,front,back,base,top,stamp;
    bool matches(P p) const {
      return p.y>=left && p.y<=right && p.x>=front && p.x<=back &&
        p.z>=base+.015 && p.z<=top+.016 &&
        (p.z>=top-.015 || p.x<=front+.095);
    }
  };
  std::vector<Track> memory;
  double last=-1;
  static double quantile(std::vector<double>& v,double fraction){
    auto it=v.begin()+size_t((v.size()-1)*fraction);
    std::nth_element(v.begin(),it,v.end());
    return *it;
  }
  void clear(){ memory.clear();last=-1; }
  std::vector<Track> update(const std::vector<P>& pts,const Params& cfg,double t){
    const double ref=cfg.at("ground_z_m"),minrise=cfg.at("step_min_m"),
      maxrise=cfg.at("step_max_m"),hold=cfg.at("step_hold_s"),
      range=cfg.at("step_range_m"),width=cfg.at("step_width_m");
    if(t<=last || t-last>hold)clear();
    last=t;
    std::vector<Track> tracks;
    if(range<=0)return tracks;
    // Overlapping lateral strips prevent a curb on a strip boundary from disappearing.
    int n=std::ceil(std::min(cfg.at("half_width_m"),range)*2/width)+1;
    std::vector<std::vector<P>> strips(2*n+1);
    for(P p:pts){
      if(p.x<0 || p.x>range || std::abs(p.y)>range || p.z<ref-.035 || p.z>ref+maxrise+.03)continue;
      int j=int(std::floor(2*p.y/width))+n;
      strips[j].push_back(p);strips[j+1].push_back(p);
    }
    for(auto& v:strips){
      if(v.size()<24)continue;
      double start=range;
      for(P p:v)if(p.z>=ref+minrise-.006)start=std::min<double>(start,p.x);
      if(start>=range)continue;
      std::vector<double> low;
      for(P p:v)if(p.x<start && p.x>=start-.22 && std::abs(p.z-ref)<.016)low.push_back(p.z);
      if(low.size()<5)continue;
      double base=quantile(low,.5);
      std::array<int,128> hist{};
      int high=0;
      for(P p:v)if(p.x<=start+.19 && p.x>=start-.025 &&
          p.z>=base+minrise-.009 && p.z<=base+maxrise+.01){
        ++hist[std::clamp(int((p.z-base)/.004),0,127)];high++;
      }
      if(high<12)continue;
      int peak=0,best=0;
      for(int k=2;k<126;k++){
        int count=0;
        for(int j=k-2;j<=k+2;j++)count+=hist[j];
        if(count>best){best=count;peak=k;}
      }
      if(best<.72*high)continue;
      std::vector<double> xs,ys,zs;
      for(P p:v)if(p.x>=start-.025 && p.x<=start+.19 &&
          std::abs(p.z-base-(peak+.5)*.004)<.012){
        xs.push_back(p.x);ys.push_back(p.y);zs.push_back(p.z);
      }
      if(xs.size()<12)continue;
      double top=quantile(zs,.5),lo=quantile(xs,.05),hi=quantile(xs,.95),
             left=quantile(ys,.05),right=quantile(ys,.95);
      if(top-base<minrise-1e-6 || top-base>maxrise || hi-lo<.045 || right-left<.055)continue;
      // Veto a raised plateau if a well sampled incline bridges the two levels.
      int bridge=0,near_floor=0,under=0;
      std::array<int,4> support{};
      for(P p:v)if(p.x>=lo-.18 && p.x<=hi && p.y>=left-.04 && p.y<=right+.04){
        if(p.x<lo && p.y>=left-.015 && p.y<=right+.015 && std::abs(p.z-base)<.014)near_floor++;
        // A second layer of ground directly below a raised object is not a riser.
        if(p.x>=lo && p.y>=left && p.y<=right && std::abs(p.z-base)<.014)under++;
        if(p.z>base+.015 && p.z<top-.014){
          bridge++;
          int k=std::clamp(int(4*(p.z-base)/(top-base)),0,3);
          support[k]++;
        }
      }
      if(under>.22*xs.size() || near_floor<4 || (bridge>cfg.at("step_bridge_ratio")*xs.size() &&
          support[1]>=3 && support[2]>=3))continue;
      tracks.push_back({left-.055,right+.055,lo-.085,hi+.055,base,top,t});
    }
    // Reuse a weak observation for a bounded time. Never refresh a track from its own prediction.
    for(const auto& old:memory){
      if(t-old.stamp>hold)continue;
      bool replaced=false;
      for(const auto& a:tracks)if(std::abs(a.front-old.front)<.08 &&
         std::abs(a.left-old.left)<width*.4){replaced=true;break;}
      if(replaced)continue;
      int matching=0,visible=0;
      std::vector<double> floorZ,topZ;
      double xx=0,xz=0,sx=0,sz=0;
      for(P p:pts){
        // front includes 85 mm padding. Use the same approach window
        // as the fresh detector, in this frame's coordinates.
        if(p.y>=old.left && p.y<=old.right && p.x>=old.front+.085-.22 &&
           p.x<old.front+.085 && std::abs(p.z-old.base)<.016)floorZ.push_back(p.z);
        if(p.x<old.front || p.x>old.back || p.y<old.left || p.y>old.right)continue;
        if(p.z>old.base+.014 && p.z<old.top+.035)visible++;
        if(std::abs(p.z-old.top)>=.012)continue;
        topZ.push_back(p.z);
        matching++;sx+=p.x;sz+=p.z;xx+=p.x*p.x;xz+=p.x*p.z;
      }
      // A newly visible incline can cross the old height without being a step.
      if(matching<3 || matching<.55*visible)continue;
      // Only contradict a held detection with fresh support for both
      // levels. Otherwise keep the original bounded weak-return hold.
      if(floorZ.size()>=5 && topZ.size()>=5 &&
         quantile(topZ,.5)-quantile(floorZ,.5)<minrise-1e-6)continue;
      double variance=xx-sx*sx/matching;
      if(variance>.0001*matching && std::abs(xz-sx*sz/matching)>.12*variance)continue;
      tracks.push_back(old);
    }
    memory=tracks;
    return tracks;
  }
};
