#pragma once
#include "cluster.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <tier4_perception_msgs/msg/detected_objects_with_feature.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>
#include <array>
#include <unordered_set>
#include <unordered_map>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <utility>
#include <chrono>
#include <string>

namespace r82 {
using Msg = tier4_perception_msgs::msg::DetectedObjectsWithFeature;
using Object = tier4_perception_msgs::msg::DetectedObjectWithFeature;
using Cloud = sensor_msgs::msg::PointCloud2;
using Key = std::uint64_t;
using Point = std::array<float,3>;
using Set = std::unordered_set<Key>;
struct Pose {double t,x,y,z,c,s;};
struct Frame {double t; Set hits;};
#include "temporal86.hpp"
struct SplitState {
  const bool enabled = std::getenv("R82_SPLIT") && std::string(std::getenv("R82_SPLIT"))=="1";
  std::deque<Pose> poses;
  std::deque<Frame> frames;
  Temporal86 temporal;
  template<class T> static double seconds(const T& h){return h.sec+1e-9*h.nanosec;}
  void push(const nav_msgs::msg::Odometry& m) {
    const auto& p=m.pose.pose.position;const auto& q=m.pose.pose.orientation;
    const double t=seconds(m.header.stamp),yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y));
    if(m.header.frame_id!="map"||m.child_frame_id!="base_link"||
       !std::isfinite(p.x+p.y+p.z+yaw)||std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>0.02)return;
    if(!poses.empty()&&t<poses.back().t-0.2) {poses.clear(); frames.clear(); temporal.reset();}
    poses.push_back({t,p.x,p.y,p.z,std::cos(yaw),std::sin(yaw)});
    while(poses.size()>160)poses.pop_front();
  }
  // Fixed, overlapping world-space samples test repeat observations. The output
  // always comes from the current cloud, never from the previous frame.
  static Key key(const Point& v,const Pose& p) {
    int x=std::floor((p.x+p.c*v[0]-p.s*v[1])/.22);
    int y=std::floor((p.y+p.s*v[0]+p.c*v[1])/.22);
    int z=std::floor((p.z+v[2])/.28);
    return ((Key(x)&0x1fffff)<<42)|((Key(y)&0x1fffff)<<21)|(Key(z)&0x1fffff);
  }
  static Point point(const Cloud& c,int i) {
    Point v;
    std::memcpy(v.data(),&c.data[i*c.point_step],12);return v;
  }
  static bool stable(const std::vector<int>& idx,const std::vector<Key>& K,const Frame& a,const Frame& b) {
    Set cells;
    for(int i:idx)cells.insert(K[i]);
    int ok=0;
    for(Key k:cells)if(a.hits.count(k)&&b.hits.count(k))++ok;
    return cells.size()>=12 && ok>=0.55*cells.size();
  }
  bool partition(const Object& o,const Pose& p,const Frame& A,const Frame& B,std::vector<Object>& output,int& parents) {
    const auto& c=o.feature.cluster;
    const int n=static_cast<int>(c.width);
    if(n<128 || o.object.classification.empty() || o.object.classification[0].label!=0)return false;
    std::vector<float> xyz(3*n);std::vector<Key> K;
    K.reserve(n);
    float xmin=1e6f,ymin=1e6f,xmax=-1e6f,ymax=-1e6f;
    for(int i=0;i<n;++i) {
      Point v=point(c,i);K.push_back(key(v,p));std::memcpy(&xyz[3*i],v.data(),12);
      xmin=std::min(xmin,v[0]);xmax=std::max(xmax,v[0]);
      ymin=std::min(ymin,v[1]);ymax=std::max(ymax,v[1]);
    }
    if(std::hypot(xmax-xmin,ymax-ymin)<6.)return false;
    ++parents;
    std::vector<int> labels;
    if(!cluster_gpu(xyz.data(),n,.12f,.20f,labels)){
      std::fprintf(stderr,"R82_SPLIT GPU fallback\n"); return false;
    }
    std::unordered_map<int,int> slot;
    std::vector<std::vector<int>> parts;
    for(int i=0;i<n;++i) {
      if(labels[i]<0)return false;
      auto r=slot.emplace(labels[i],static_cast<int>(parts.size()));
      if(r.second)parts.emplace_back();
      parts[r.first->second].push_back(i);
    }
    std::stable_sort(parts.begin(),parts.end(),[](auto& a,auto& b){return a.size()>b.size();});
    int retained=0;
    const int min_part=std::max(32,n/60);
    for(const auto& v:parts) {
      if(static_cast<int>(v.size())<min_part)break;
      if(!stable(v,K,A,B))return false;
      ++retained;
    }
    if(retained<2||retained>8)return false;
    // Preserve every point. Assign small pieces to nearest retained component,
    // reject the split if residuals are substantial or isolated.
    int residual=0;
    for(int j=retained;j<static_cast<int>(parts.size());++j)residual+=static_cast<int>(parts[j].size());
    if(residual>std::min(160,n/12))return false;
    std::vector<int> extra;
    for(int k=retained;k<static_cast<int>(parts.size());++k) {
      float best=std::numeric_limits<float>::infinity();int nearest=-1;
      for(int i:parts[k])for(int j=0;j<retained;++j)for(int u:parts[j]){
        float dx=xyz[3*i]-xyz[3*u],dy=xyz[3*i+1]-xyz[3*u+1],dz=xyz[3*i+2]-xyz[3*u+2];
        float dd=dx*dx+dy*dy+dz*dz;
        if(dd<best){best=dd;nearest=j;}
      }
      if(nearest<0||best>.55f*.55f)return false;
      extra.push_back(nearest);
    }
    for(int k=retained;k<static_cast<int>(parts.size());++k){
      auto& dst=parts[extra[k-retained]];dst.insert(dst.end(),parts[k].begin(),parts[k].end());
    }
    std::vector<Object> split;
    std::vector<bool> used(n,false);
    for(int j=0;j<retained;++j) {
      if(!stable(parts[j],K,A,B))return false;
      Object a=o;
      auto& out=a.feature.cluster;
      out.width=parts[j].size();out.row_step=out.width*out.point_step;out.data.resize(out.row_step);
      double s[3]={};
      int m=0;
      for(int i:parts[j]){
        if(used[i])return false;
        used[i]=true;
        std::memcpy(&out.data[m*out.point_step],&c.data[i*c.point_step],c.point_step);++m;
        for(int f=0;f<3;++f)s[f]+=xyz[3*i+f];
      }
      auto& pos=a.object.kinematics.pose_with_covariance.pose.position;
      pos.x=s[0]/m;pos.y=s[1]/m;pos.z=s[2]/m;
      split.push_back(std::move(a));
    }
    if(std::find(used.begin(),used.end(),false)!=used.end())return false;
    for(auto& a:split)output.push_back(std::move(a));
    return true;
  }
  void run(Msg& output) {
    const auto h=output.header.stamp;const double t=seconds(h);
    int parents=0,splits=0,added=0;std::size_t points=0;
    auto info=[&](const char* state){
      if(state[0]!='a') temporal.reset();
      std::fprintf(stderr,"R82_SPLIT %d.%09u state=%s parents=%d splits=%d added=%d points=%zu\n",
        h.sec,h.nanosec,state,parents,splits,added,points);};
    if(poses.empty()||output.header.frame_id!="base_link"){info("pose");return;}
    auto it=std::min_element(poses.begin(),poses.end(),[&](const Pose& a,const Pose& b){
      return std::abs(a.t-t)<std::abs(b.t-t);});
    if(std::abs(it->t-t)>.09){info("pose");return;}
    if(!frames.empty() && (t<=frames.back().t||t-frames.back().t>.36))frames.clear();
    while(!frames.empty()&&frames.front().t<t-1.15)frames.pop_front();
    Frame next{t,{}};
    next.hits.reserve(12000);
    for(const auto& o:output.feature_objects) {
      const auto& c=o.feature.cluster;
      if(c.height!=1||c.is_bigendian||c.point_step<12||c.data.size()!=c.width*c.point_step||c.fields.size()<3){info("format");return;}
      for(int i=0;i<3;++i)if(c.fields[i].offset!=4U*i||c.fields[i].datatype!=7||c.fields[i].name!=std::string(1,"xyz"[i])){info("format");return;}
      points+=c.width;
      for(unsigned i=0;i<c.width;++i){
        const auto v=point(c,i);
        if(!std::isfinite(v[0]+v[1]+v[2])){info("format");return;}
        next.hits.insert(key(v,*it));
      }
    }
    const Frame* A=nullptr;const Frame* B=nullptr;
    for(auto& f:frames){
      if(t-f.t>=.28)A=&f;
      if(t-f.t>=.70)B=&f;
    }
    if(A&&B&&A->t-B->t>.18){
      std::vector<Object> updated;updated.reserve(output.feature_objects.size()+12);
      for(auto& obj:output.feature_objects){
        const int before=updated.size();
        if(partition(obj,*it,*A,*B,updated,parents)){
          ++splits;added+=static_cast<int>(updated.size())-before-1;
        }else updated.push_back(std::move(obj));
      }
      output.feature_objects.swap(updated);
      temporal.run(output,t,*it,*A,*B,key,point);
      info("active");
    }else info("warmup");
    frames.push_back(std::move(next));
  }
};
}
