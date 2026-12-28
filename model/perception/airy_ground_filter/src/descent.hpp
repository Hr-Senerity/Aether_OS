#pragma once
// Signed longitudinal grade and observed negative edges in a gravity-aligned cloud.
struct Descent {
  struct Edge {double x,y,z,depth,dx,dy;
    bool uncertain=false;
    bool matches(P p) const {
      return std::abs(p.y-y)<=dy && p.x>=x-1.5*dx && p.x<x+2.5*dx &&
        p.z<=z+.012 && p.z>=z-depth-.016;
    }
  };
  std::vector<Edge> edges;
  bool inferred=false, blind=false, possible=false;
  double shelfEnd=0;
  // Missing lip: a low, nearly level first return may also be a hidden ramp
  // landing. Report uncertainty separately from measured or steep-bound drops.
  void checkShelf(const std::vector<P>& pts,const Params& cfg){
    const double margin=cfg.at("drop_uncertainty_m"),base=cfg.at("ground_z_m");
    const double reach=std::min(cfg.at("drop_range_m"),cfg.at("shelf_range_m"));
    if(inferred || margin<=0 || reach<=0 || cfg.at("blind_range_m")<=0)return;
    for(const auto& e:edges)if(std::abs(e.y)<width)return;
    const int n=int(std::ceil(reach*100));
    std::vector<std::vector<double>> grid(4*n);
    for(P p:pts){
      if(p.x<0 || p.x>=reach || std::abs(p.y)>=width || p.z>base+.03 || p.z<base-.60)continue;
      int j=std::clamp(int((p.y/width+1)*2),0,3);
      grid[n*j+std::min(n-1,int(p.x*100))].push_back(base-p.z);
    }
    struct Strip {double depth=0;int first=0,last=0;bool level=false;};
    std::array<Strip,4> strips{};
    for(int j=0;j<4;j++){
      Strip cur;
      std::vector<double> h;
      for(int i=0;i<n && h.size()<7;i++){
        double d=median(grid[n*j+i]);
        if(!std::isfinite(d)){
          if(h.size()==1 && i==cur.first+1){h.clear();continue;}
          if(!h.empty())break;
          continue;
        }
        if(h.empty())cur.first=i;
        h.push_back(d);cur.last=i;
      }
      if(h.size()>=3 && cur.first>=3){
        double delta=(h.back()+h[h.size()-2]-h[0]-h[1])*.5;
        auto mm=std::minmax_element(h.begin(),h.end());
        cur.level=h.size()>=4 && std::abs(delta)<.0014*(h.size()-2) &&
          h[0]-cur.first*std::max(0.,delta)/(h.size()-2)>.012;
        if(*mm.second-*mm.first<.012 && h[0]>.02)
          cur.depth=median(h);
      }
      strips[j]=cur;
    }
    const double threshold=cfg.at("drop_min_m")-margin;
    double best=-1e6;
    Edge selected{};
    for(int i=0;i<4;i++)for(int j=i+1;j<4;j++){
      const auto& a=strips[i];const auto& b=strips[j];
      double dz=std::abs(a.depth-b.depth),gap=std::abs(a.first-b.first);
      if(!(a.level||b.level) || std::min(a.depth,b.depth)<threshold ||
         dz>=.012 || gap>4)continue;
      double stop=(std::max(a.last,b.last)+1)*.01;
      if(ok && start<stop)continue;
      // A missing middle strip is acceptable. Contradictory surface support is not.
      bool conflict=false;
      for(int k=i+1;k<j;k++){
        int high=0;
        for(int l=std::max(a.first,b.first);l<=std::max(a.last,b.last);l++)
          if(median(grid[n*k+l])<threshold-.005)high++;
        if(high>=2)conflict=true;
      }
      if(conflict)continue;
      double score=2*(a.level+b.level)+.25*(a.last-a.first+b.last-b.first)
         -dz/.012-gap*.25-.5*(j-i-1)-.2*std::abs(i+j-3);
      if(score>best){
        best=score;shelfEnd=stop;
        selected={std::min(a.first,b.first)*.01,(i+j-3)*width*.25,base,
                  (a.depth+b.depth)*.5,.01,(j-i+1)*width*.25};
      }
    }
    if(best>-1e6){
      edges.insert(edges.begin(),selected);
      possible=inferred=true;blind=false;
    }
  }
  // The upper lip can lie entirely inside the minimum range. Require a low
  // shelf closer than even a steep continuous grade could reach.
  void checkBlindZone(const std::vector<P>& pts,const Params& cfg){
    const double base=cfg.at("ground_z_m"),limit=cfg.at("drop_min_m");
    const double reach=std::min(cfg.at("blind_range_m"),cfg.at("drop_range_m"));
    if(!edges.empty() || falling || reach<=0)return;
    const double half=cfg.at("profile_half_width_m"), dx=reach/10;
    const double slope=std::tan(cfg.at("steep_limit_deg")*rad);
    std::vector<double> bins[4][10], depths;
    for(P p:pts){
      if(p.x<0 || p.x>=reach || std::abs(p.y)>=half || p.z>base+.04 || p.z<base-.60)continue;
      int j=std::clamp(int((p.y/half+1)*2),0,3),i=std::min(9,int(p.x/dx));
      bins[j][i].push_back(base-p.z);
    }
    int supported=0, first=-1,last=-1;
    double closest=reach;
    for(int j=0;j<4;j++){
      double h[10];int n=0;
      for(int i=0;i<10;i++){
        h[i]=median(bins[j][i]);
        if(std::isfinite(h[i]))n++;
      }
      if(n>=2)supported++;
      int i=0;while(i<10 && !std::isfinite(h[i]))i++;
      if(i>7 || h[i]<std::max(limit,(i+1)*dx*slope+.012))continue;
      if(!(std::abs(h[i]-h[i+1])<.022 && std::abs(h[i]-h[i+2])<.021))continue;
      if(last!=j-1 || (!depths.empty() && std::abs(depths.back()-h[i])>.025)){
        depths.clear();closest=reach;first=-1;
      }
      if(first<0)first=j;
      last=j;closest=std::min(closest,i*dx);
      for(int k=i;k<10;k++)if(std::abs(h[k]-h[i])<.027)depths.push_back(h[k]);
      if(last>first && median(depths)>=limit)break;
    }
    if(last>first && median(depths)>=limit){
      inferred=true;
      edges.push_back({closest,(first+last-3)*half*.25,base,median(depths),dx,half*.5});
    }else blind=supported<2;
  }
  Cell surface;
  double start=0,end=0,width=0;
  bool ok=false,falling=false;
  static double median(std::vector<double>& v){
    if(v.size()<3)return NAN;
    auto i=v.begin()+v.size()/2;std::nth_element(v.begin(),i,v.end());return *i;
  }
  void detect(const std::vector<P>& pts,const Params& cfg){
    double base=cfg.at("ground_z_m"),bench=cfg.at("bench_range_m");
    double range=cfg.at("drop_range_m"),limit=cfg.at("drop_min_m");
    width=cfg.at("profile_half_width_m");
    double dx=bench>0?.02:.05,dy=bench>0?.05:.12;
    int nx=std::ceil(range/dx),ny=std::ceil(std::min(range,cfg.at("half_width_m"))/dy);
    std::vector<std::vector<double>> bins(std::ceil(bench*100));
    // The voxel origin is in lidar_link. In body axes consecutive retained
    // returns can fall in one bin, leaving its neighbour empty. Evaluate
    // staggered grids independently, requiring the full spatial vote in each.
    for(int phase=0;phase<(bench>0?1:2);phase++){
      const double offset=phase*.5*dx;
      const size_t first=edges.size();
      std::vector<std::vector<double>> bands(nx*ny*2);
      // A 5 cm voxel grid often leaves only two independent lateral returns
      // in a vehicle bin. Never infer a shelf from repeated hits on one ray.
      std::vector<std::vector<P>> samples(bench<=0?bands.size():0);
      std::vector<double> ymin(bands.size(),1e9),ymax(bands.size(),-1e9);
      for(auto p:pts){
        if(p.x<0 || p.z>base+.10 || p.z<base-.60)continue;
        if(p.x<range && std::abs(p.y)<ny*dy){
          if(p.x<offset)continue;
          int ix=int((p.x-offset)/dx),iy=int(std::floor(p.y/dy))+ny;
          if(ix<nx && iy>=0 && iy<2*ny){
            int k=iy*nx+ix;
            bands[k].push_back(p.z);
            if(bench<=0)samples[k].push_back(p);
            ymin[k]=std::min<double>(ymin[k],p.y);
            ymax[k]=std::max<double>(ymax[k],p.y);
          }
        }
        if(p.x<bench && std::abs(p.y)<width && p.z>base-.25 && size_t(p.x*100)<bins.size())
          bins[size_t(p.x*100)].push_back(p.z);
      }
      // Two consecutive samples on each side. No interpolation across missing returns.
      for(int j=0;j<ny*2;j++){
        std::vector<double> h(nx);
        for(int i=0;i<nx;i++){
          int k=j*nx+i;
          auto& b=bands[k];
          h[i]=median(b);
          // Keep all four longitudinal bins and the adjacent-strip vote below.
          if(bench<=0 && b.size()==2 && ymax[k]-ymin[k]>=.025 &&
             std::abs(b[0]-b[1])<=.014)h[i]=(b[0]+b[1])*.5;
        }
        // The height vector was partitioned by nth_element. Recover XY from
        // the original observations, including ties and the two-point mean.
        std::vector<P> rep(nx);
        if(bench<=0)for(int i=0;i<nx;i++){
          if(!std::isfinite(h[i]))continue;
          const auto& points=samples[j*nx+i];
          double x=0,y=0;
          size_t count=0;
          for(const auto& p:points){
            if(points.size()!=2 && p.z!=h[i])continue;
            x+=p.x;y+=p.y;++count;
          }
          if(!count){h[i]=NAN;continue;}
          rep[i].x=x/count;rep[i].y=y/count;
        }
        for(int i=2;i+1<nx;i++){
          if(!std::isfinite(h[i-2]+h[i-1]+h[i]+h[i+1]))continue;
          double delta=h[i-1]-h[i];
          if(delta<limit-1e-6 || delta<=dx*std::tan(cfg.at("steep_limit_deg")*rad)+.004 ||
             std::abs(h[i-1]-base)>.035 || h[i]>base-.025 ||
             std::abs(h[i-1]-h[i-2])>.014 || std::abs(h[i+1]-h[i])>.014)continue;
          const double span=std::hypot(rep[i-1].x-rep[i].x,rep[i-1].y-rep[i].y);
          const bool ambiguous=bench<=0 && delta<=span*std::tan(cfg.at("max_slope_deg")*rad);
          edges.push_back({i*dx+offset,(j-ny+.5)*dy,h[i-1],delta,dx,dy*.5,ambiguous});
        }
      }
      // An isolated strip may be a side wall or an occlusion. Require lateral agreement.
      const std::vector<Edge> candidates(edges.begin()+first,edges.end());
      edges.resize(first);
      for(const auto& e:candidates){
        Edge voted=e;
        bool supported=false;
        for(const auto& f:candidates){
          const double lateral=std::abs(e.y-f.y);
          if(lateral>.5*dy && lateral<1.5*dy && std::abs(e.x-f.x)<=1.1*dx &&
             std::abs(e.depth-f.depth)<.025){
            supported=true;
            voted.uncertain=voted.uncertain || f.uncertain;
          }
        }
        if(supported)edges.push_back(voted);
      }
      if(first){
        const auto voted_edges=edges;
        for(size_t i=first;i<edges.size();i++)for(size_t j=0;j<first;j++){
          if(std::abs(edges[i].y-edges[j].y)<.5*dy && std::abs(edges[i].x-edges[j].x)<dx){
            edges[i].uncertain=edges[i].uncertain || voted_edges[j].uncertain;
            edges[j].uncertain=edges[j].uncertain || voted_edges[i].uncertain;
          }
        }
      }
    }
    if(bench<=0)return;
    // Find a connected falling profile. A broad flat landing must not dominate the fit.
    std::vector<double> z;
    for(auto& b:bins)z.push_back(median(b));
    const int n=int(z.size());
    double best=0;
    for(int i=0;i+6<n;i++){
      // On a low mount, the first visible part of a ramp may already be far below the lip.
      if(!std::isfinite(z[i]) || (cfg.at("lidar_height_m")==0 && z[i]<base-.012))continue;
      for(int j=i+1;j<n;j++){
        if(!std::isfinite(z[j]) || std::abs(z[j]-z[j-1])>.023)break;
        if(j-i<6 || z[j]>base-.018 || z[i]-z[j]<.026)continue;
        double a=(z[j]-z[i])/((j-i)*.01);
        if(a>=-std::tan(cfg.at("ramp_deg")*rad))continue;
        double err=0;
        for(int k=i;k<=j;k++)err=std::max(err,std::abs(z[k]-z[i]-a*(k-i)*.01));
        if(err>.014)continue;
        double score=(z[i]-z[j])-.65*err+.001*(j-i);
        if(score>best){best=score;start=i*.01;end=(j+1)*.01;}
      }
    }
    if(!best)return;
    falling=true; // Never replace a rejected falling profile with a background ascent.
    // Stop before a flat landing starts biasing the grade towards zero.
    for(int k=int(std::round(start*100))+6;k+3<n && k*.01<end;k++){
      if(z[k]<base-.025 && std::abs(z[k+1]-z[k])<.006 &&
         std::abs(z[k+2]-z[k])<.006 && std::abs(z[k+3]-z[k])<.007){
        end=(k+1)*.01;break;
      }
    }
    // Include sparse near-side returns, without bridging missing cells.
    int first=int(std::round(start*100));
    for(int k=first-1;k>=0 && k>=first-4 && std::isfinite(z[k]);k--){
      if(std::abs(z[k]-z[k+1])>.018)break;
      start=k*.01;
    }
    std::vector<P> v;
    for(P p:pts)if(p.x>=start && p.x<end && std::abs(p.y)<width &&
       size_t(p.x*100)<z.size() && std::abs(p.z-z[size_t(p.x*100)])<.016)v.push_back(p);
    if(v.size()<45 || !plane(surface,v,.010))return;
    for(int k=0;k<2;k++){
      v.erase(std::remove_if(v.begin(),v.end(),[&](P p){
        return std::abs(p.z-surface.at(p.x,p.y))>.009;}),v.end());
      if(v.size()<40 || !plane(surface,v,.008))return;
    }
    ok=surface.a<-std::tan(cfg.at("ramp_deg")*rad) &&
       std::hypot(surface.a,surface.b)<=std::tan(cfg.at("steep_limit_deg")*rad);
  }
  bool contains(P p) const {
    return ok && p.x>=start && p.x<end && std::abs(p.y)<width &&
           std::abs(p.z-surface.at(p.x,p.y))<.012;
  }
};
