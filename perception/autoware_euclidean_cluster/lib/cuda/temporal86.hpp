#pragma once
// Included in namespace r82, after the native R85 point/pose aliases.
// This layer only partitions current measurements. History contains native
// groups before this layer, so a decision can never prolong its own lifetime.
struct Temporal86 {
  using Clock = std::chrono::steady_clock;
  using KeyFn = Key (*)(const Point &, const Pose &);
  using ReadFn = Point (*)(const Cloud &, int);
  struct Cell {
    double x=0,y=0,z=0;
    int n=0, owner=-1;
    void add(double a,double b,double c) {x+=a;y+=b;z+=c;++n;}
    void finish(){x/=n;y/=n;z/=n;}
    double dist2(const Cell& b) const {
      const double u=x-b.x,v=y-b.y,w=z-b.z;return u*u+v*v+w*w;
    }
  };
  struct Group {
    std::unordered_map<Key,Cell> cells;
    Cell center;
    std::size_t index=0;
    double span=0.;
  };
  struct Samples {double t;std::vector<Group> groups;};
  struct Pair {const Group *a=nullptr,*b=nullptr;double t=0;};
  std::deque<Samples> recent;
  const bool enabled=!std::getenv("R86_TEMPORAL") || std::string(std::getenv("R86_TEMPORAL"))!="0";
  const bool trace=std::getenv("R86_TRACE")!=nullptr;
  void reset(){recent.clear();}
  enum Result { ok, history, no_pair, inconsistent, ambiguous, novel, unstable, integrity, budget, count };
  static constexpr int min_child=256;

  // Exact occupied 3D cell intersections; no soft match for anchor selection.
  static bool seen(const Group& prior,const Group& g,int& matched){
    matched=0;
    int hits=0;
    for(const auto& kv:prior.cells){
      auto it=g.cells.find(kv.first);
      if(it!=g.cells.end()){++hits;matched+=it->second.n;}
    }
    return hits>=16 && hits*100>=45*int(prior.cells.size());
  }
  static bool aligned(const Group& a,const Group& b){
    if(a.center.dist2(b.center)>.45*.45)return false;
    int n=0;
    return seen(a,b,n)&&n*2>=b.center.n;
  }
  // Two native observations of the same separate large clusters are needed.
  Result find_pair(const Group& g,double t,Pair& one,Pair& earlier) const {
    if(recent.size()<2)return history;
    for(auto it=recent.rbegin();it!=recent.rend();++it){
      if(t-it->t<.04 || t-it->t>1.05)continue;
      if(one.a && one.t-it->t<.075)continue;
      Pair candidate;candidate.t=it->t;
      int total=0;
      for(const auto& q:it->groups){
        const int m=q.center.n,n=g.center.n;
        if(m*20<n || m*100>95*n || q.center.dist2(g.center)>g.span*g.span)continue;
        int support=0;
        if(!seen(q,g,support) || support*20<n)continue;
        if(!candidate.a)candidate.a=&q;
        else if(!candidate.b)candidate.b=&q;
        else {candidate.a=nullptr;break;}
        total+=support;
      }
      if(!candidate.a||!candidate.b||total*100<55*g.center.n)continue;
      if(candidate.a->center.dist2(candidate.b->center)<1.8*1.8)continue;
      if(!one.a){one=candidate;continue;}
      if(one.a->center.dist2(candidate.b->center)<one.a->center.dist2(candidate.a->center))
        std::swap(candidate.a,candidate.b);
      if(!aligned(*one.a,*candidate.a)||!aligned(*one.b,*candidate.b))continue;
      earlier=candidate;
      return ok;
    }
    return one.a?inconsistent:no_pair;
  }
  static Key neighbor(Key k,int x,int y,int z){
    constexpr Key mask=0x1fffff;
    return ((((k>>42)+x)&mask)<<42)|((((k>>21)+y)&mask)<<21)|((k+z)&mask);
  }
  static void probe(const Group& a,Key key,const Cell& c,double& d){
    auto it=a.cells.find(key);
    if(it!=a.cells.end())d=std::min(d,c.dist2(it->second));
  }
  // Look up prior cell centroids in metric space. Most cells need only
  // four probes. Unseen cells get a bounded nearest-neighbour search.
  static int owner(Key key,const Cell& c,const Pair& one,const Pair& earlier,bool& tie){
    double d[2]={1.e20,1.e20};
    const auto visit=[&](Key k){
      probe(*one.a,k,c,d[0]);probe(*earlier.a,k,c,d[0]);
      probe(*one.b,k,c,d[1]);probe(*earlier.b,k,c,d[1]);
    };
    visit(key);
    for(int r=1;r<=2 && std::min(d[0],d[1])>(r==1?.18*.18:.35*.35);++r)
      for(int i=-r;i<=r;++i)for(int j=-r;j<=r;++j)for(int k=-r;k<=r;++k)
        if(std::max({std::abs(i),std::abs(j),std::abs(k)})==r)visit(neighbor(key,i,j,k));
    tie=std::abs(std::sqrt(d[0])-std::sqrt(d[1]))<.07;
    if(std::min(d[0],d[1])>.50*.50)return 2;
    return d[0]<=d[1]?0:1;
  }
  Result split(Group& g,const Object& obj,const Pose& p,const Frame& A,const Frame& B,
               double t,KeyFn key,ReadFn point,Clock::time_point end,std::vector<Object>& out){
    Pair latest,earlier;
    const auto found=find_pair(g,t,latest,earlier);
    if(found!=ok)return found;
    int tied=0,checks=0;
    int size[3]={},cells[3]={},hits[3]={},weight[3]={};
    Cell center[3];
    double lo[3][3],hi[3][3];
    for(int j=0;j<3;++j)for(int k=0;k<3;++k){lo[j][k]=1.e15;hi[j][k]=-1.e15;}
    for(auto& kv:g.cells){
      if((++checks%64)==0 && Clock::now()>end)return budget;
      auto& c=kv.second;bool tie=false;
      const int j=owner(kv.first,c,latest,earlier,tie);
      c.owner=j;
      if(tie && j!=2)tied+=c.n;
      ++cells[j];size[j]+=c.n;
      if(A.hits.count(kv.first)&&B.hits.count(kv.first)){++hits[j];weight[j]+=c.n;}
      double a[3]={c.x,c.y,c.z};
      for(int k=0;k<3;++k){lo[j][k]=std::min(lo[j][k],a[k]);hi[j][k]=std::max(hi[j][k],a[k]);}
      center[j].add(c.x*c.n,c.y*c.n,c.z*c.n);
    }
    if(tied*100>g.center.n*2)return ambiguous;
    // Never attach unobserved distant points to a static anchor. Only one
    // compact residual of detectable size can pass as an independent UNKNOWN.
    if(size[2] && (size[2]<8 || size[2]*100>g.center.n*3 ||
       std::hypot(hi[2][0]-lo[2][0],hi[2][1]-lo[2][1])>2.5 || hi[2][2]-lo[2][2]>2.5))
      return novel;
    for(int j=0;j<2;++j){
      const auto& seed=(j==0?latest.a:latest.b)->center;
      if(size[j]<min_child || size[j]*20<g.center.n ||
          size[j]*2<seed.n || size[j]>seed.n*2 || cells[j]<24 ||
          std::hypot(hi[j][0]-lo[j][0],hi[j][1]-lo[j][1])<2.5)return inconsistent;
      center[j].n=size[j];center[j].finish();
      if(center[j].dist2(seed)>.45*.45)return inconsistent;
      // Require independent support from both native map history windows.
      // Sparse fringe voxels must not outweigh thousands of stable core points.
      if(hits[j]*100<40*cells[j] || weight[j]*100<60*size[j])return unstable;
    }
    if(Clock::now()>end)return budget;
    const auto& cloud=obj.feature.cluster;
    const int n=size[2]?3:2;
    int writes[3]={};
    std::vector<Object> children;children.reserve(n);
    for(int j=0;j<n;++j){
      children.emplace_back(obj);
      auto& q=children.back().feature.cluster;
      q.width=size[j];q.row_step=q.width*q.point_step;q.data.resize(q.row_step);
      auto& origin=children.back().object.kinematics.pose_with_covariance.pose.position;
      origin.x=origin.y=origin.z=0.;
    }
    for(int i=0;i<g.center.n;++i){
      const auto v=point(cloud,i);const auto hit=g.cells.find(key(v,p));
      if(hit==g.cells.end())return integrity;
      const int j=hit->second.owner;
      if(j<0||j>=n||writes[j]>=size[j])return integrity;
      auto& child=children[j];
      auto& q=child.feature.cluster;
      std::memcpy(&q.data[writes[j]++*q.point_step],&cloud.data[i*cloud.point_step],q.point_step);
      auto& origin=child.object.kinematics.pose_with_covariance.pose.position;
      origin.x+=v[0];origin.y+=v[1];origin.z+=v[2];
    }
    for(int j=0;j<n;++j){
      if(writes[j]!=size[j]||!writes[j])return integrity;
      auto& origin=children[j].object.kinematics.pose_with_covariance.pose.position;
      origin.x/=size[j];origin.y/=size[j];origin.z/=size[j];
    }
    if(Clock::now()>end)return budget;
    if(trace)std::fprintf(stderr,"R86_PAIR t=%.9f source=%zu xyz=%.2f,%.2f,%.2f prior=%.3f,%.3f n=%d children=%d,%d,%d tied=%d\n",
      t,g.index,g.center.x,g.center.y,g.center.z,t-latest.t,t-earlier.t,g.center.n,size[0],size[1],size[2],tied);
    out.swap(children);
    return ok;
  }
  void run(Msg& msg,double t,const Pose& p,const Frame& A,const Frame& B,KeyFn key,ReadFn point){
    if(!enabled)return;
    const auto start=Clock::now(),end=start+std::chrono::milliseconds(14);
    if(!recent.empty() && (t<=recent.back().t || t-recent.back().t>.36))reset();
    while(!recent.empty() && (t-recent.front().t>1.05||recent.size()>=12))recent.pop_front();
    Samples next{t,{}};
    auto& src=msg.feature_objects;
    int counter[count]={};
    std::size_t used=0;
    for(std::size_t i=0;i<src.size();++i){
      const auto& o=src[i];const auto& c=o.feature.cluster;
      if(c.width<min_child || o.object.classification.empty() || o.object.classification.front().label!=0)
        continue;
      used+=c.width;
      if(used>65000 || c.width>20000 || c.point_step>128 || next.groups.size()>=24 || Clock::now()>end){
        ++counter[budget];break;
      }
      Group g;g.index=i;g.cells.reserve(c.width/3);
      double x0=1.e15,y0=1.e15,x1=-1.e15,y1=-1.e15;
      for(unsigned j=0;j<c.width;++j){
        const auto v=point(c,j);
        const double x=p.x+p.c*v[0]-p.s*v[1],y=p.y+p.s*v[0]+p.c*v[1],z=p.z+v[2];
        x0=std::min(x,x0);y0=std::min(y,y0);x1=std::max(x,x1);y1=std::max(y,y1);
        g.center.add(x,y,z);g.cells[key(v,p)].add(x,y,z);
      }
      g.span=std::hypot(x1-x0,y1-y0);
      if(g.span<2.5 || g.cells.size()<24)continue;
      g.center.finish();
      for(auto& kv:g.cells)kv.second.finish();
      next.groups.push_back(std::move(g));
    }
    std::vector<std::vector<Object>> replacements;
    replacements.resize(next.groups.size());
    for(std::size_t i=0;i<next.groups.size() && !counter[budget];++i){
      auto& g=next.groups[i];
      if(g.span<6. || g.center.n<1024)continue;
      auto why=Clock::now()>end?budget:split(g,src[g.index],p,A,B,t,key,point,end,replacements[i]);
      ++counter[why];
      if(trace && why!=ok)std::fprintf(stderr,"R86_REJECT t=%.9f source=%zu x=%.2f y=%.2f n=%d reason=%d\n",
        t,g.index,g.center.x,g.center.y,g.center.n,int(why));
    }
    if(Clock::now()>end)counter[budget]=1;
    if(counter[budget]){
      // All-or-nothing fallback for the current frame on resource exhaustion.
      counter[ok]=0;reset();
    }else{
      if(counter[ok]){
        decltype(msg.feature_objects) result;result.reserve(src.size()+counter[ok]*2);
        std::size_t j=0;
        for(std::size_t i=0;i<src.size();++i){
          if(j<next.groups.size() && next.groups[j].index==i){
            if(!replacements[j].empty()){
              for(auto& q:replacements[j])result.emplace_back(std::move(q));
              ++j;continue;
            }
            ++j;
          }
          result.emplace_back(std::move(src[i]));
        }
        src.swap(result);
      }
      recent.emplace_back(std::move(next));
    }
    std::fprintf(stderr,"R86_TEMPORAL %.9f ok=%d history=%d no_pair=%d inconsistent=%d ambiguous=%d novel=%d unstable=%d integrity=%d budget=%d us=%ld\n",
      t,counter[ok],counter[history],counter[no_pair],counter[inconsistent],counter[ambiguous],
      counter[novel],counter[unstable],counter[integrity],counter[budget],
      long(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-start).count()));
  }
};
