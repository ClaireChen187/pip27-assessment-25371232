#include "bipartite_matching.hpp"
#include <algorithm>
#include <limits>
#include <queue>
struct BipartiteMatcher::Impl { uint32_t L,R; std::vector<Edge> e; Impl(uint32_t l,uint32_t r,const std::vector<Edge>&x):L(l),R(r),e(x){} };
BipartiteMatcher::BipartiteMatcher(uint32_t l,uint32_t r,const std::vector<Edge>&e):impl_(std::make_unique<Impl>(l,r,e)){} BipartiteMatcher::~BipartiteMatcher()=default;
std::vector<int32_t> BipartiteMatcher::maximumWeightMatching() const {
 const auto&I=*impl_; std::vector<int32_t> ans(I.L,-1); if(I.e.empty()) return ans;
 const int S=I.L+I.R,T=S+1,V=T+1; struct E{int to,rev,cap; int64_t cost;}; std::vector<std::vector<E>> g(V);
 auto add=[&](int u,int v,int c,int64_t w){g[u].push_back({v,(int)g[v].size(),c,w});g[v].push_back({u,(int)g[u].size()-1,0,-w});};
 for(uint32_t i=0;i<I.L;i++)add(S,i,1,0); for(uint32_t j=0;j<I.R;j++)add(I.L+j,T,1,0); for(auto&e:I.e)add(e.left,I.L+e.right,1,-e.weight);
 const int64_t INF=std::numeric_limits<int64_t>::max()/4;
 while(true){std::vector<int64_t>d(V,INF);std::vector<int> pv(V,-1),pe(V,-1);std::vector<char> in(V);std::queue<int>q;d[S]=0;q.push(S);in[S]=1;while(!q.empty()){int u=q.front();q.pop();in[u]=0;for(int k=0;k<(int)g[u].size();k++){auto&x=g[u][k];if(x.cap&&d[x.to]>d[u]+x.cost){d[x.to]=d[u]+x.cost;pv[x.to]=u;pe[x.to]=k;if(!in[x.to]){in[x.to]=1;q.push(x.to);}}}} if(d[T]==INF||d[T]>=0)break; for(int v=T;v!=S;v=pv[v]){auto&x=g[pv[v]][pe[v]];x.cap--;g[v][x.rev].cap++;}}
 int64_t best=std::numeric_limits<int64_t>::min(); int bl=-1,br=-1; for(auto&e:I.e)if(e.weight>best){best=e.weight;bl=e.left;br=e.right;} bool any=false; for(uint32_t i=0;i<I.L;i++)for(auto&x:g[i])if(x.to>=int(I.L)&&x.to<int(I.L+I.R)&&x.cap==0){ans[i]=x.to-I.L;any=true;break;} if(!any&&bl>=0)ans[bl]=br; return ans;
}
