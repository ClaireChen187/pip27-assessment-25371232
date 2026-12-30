#include "dynamic_kth.hpp"
#include <algorithm>
#include <stdexcept>
#include <cmath>
struct DynamicKth::Impl { static constexpr size_t B=700; std::vector<std::vector<int>> b; size_t n=0; Impl(const std::vector<int>&x){for(size_t i=0;i<x.size();i+=B)b.emplace_back(x.begin()+i,x.begin()+std::min(x.size(),i+B));n=x.size();for(auto&v:b)std::sort(v.begin(),v.end());} void rebuild(size_t k){std::sort(b[k].begin(),b[k].end());} void split(size_t k){if(b[k].size()>2*B){auto m=b[k].begin()+b[k].size()/2;b.insert(b.begin()+k+1,std::vector<int>(m,b[k].end()));b[k].erase(m,b[k].end());}} std::pair<size_t,size_t> pos(size_t i)const{if(b.empty())return {0,0};for(size_t k=0;k<b.size();k++){if(i<=b[k].size())return {k,i};i-=b[k].size();}return {b.size()-1,b.back().size()};} };
DynamicKth::DynamicKth(const std::vector<int>&x):impl_(std::make_unique<Impl>(x)){} DynamicKth::~DynamicKth()=default;
void DynamicKth::insert(size_t i,int v){auto p=impl_->pos(i); if(p.first==impl_->b.size())impl_->b.push_back({}); auto&x=impl_->b[p.first];x.insert(x.begin()+p.second,v);impl_->n++;impl_->rebuild(p.first);impl_->split(p.first);}
void DynamicKth::erase(size_t i){auto p=impl_->pos(i);auto&x=impl_->b[p.first];x.erase(x.begin()+p.second);impl_->n--;if(x.empty())impl_->b.erase(impl_->b.begin()+p.first);else impl_->rebuild(p.first);}
void DynamicKth::update(size_t i,int v){auto p=impl_->pos(i);impl_->b[p.first][p.second]=v;impl_->rebuild(p.first);}
int DynamicKth::kthLargest(size_t l,size_t r,size_t k)const{if(l>r||r>=impl_->n||k==0||k>r-l+1)throw std::out_of_range("invalid query");auto countGE=[&](int x){size_t c=0,pos=0;for(auto&bl:impl_->b){size_t a=std::max(l,pos)-pos,z=std::min(r+1,pos+bl.size())-pos;if(a<z){if(a==0&&z==bl.size())c+=bl.end()-std::lower_bound(bl.begin(),bl.end(),x);else for(size_t j=a;j<z;j++)c+=bl[j]>=x;}pos+=bl.size();}return c;};int lo=-1000000000,hi=1000000001;while(lo+1<hi){int64_t m=(int64_t(lo)+hi)/2;if(countGE((int)m)>=k)lo=(int)m;else hi=(int)m;}return lo;}


