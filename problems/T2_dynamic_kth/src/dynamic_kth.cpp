#include "dynamic_kth.hpp"
#include <algorithm>
#include <stdexcept>
struct DynamicKth::Impl { std::vector<int> a; explicit Impl(const std::vector<int>&x):a(x){} };
DynamicKth::DynamicKth(const std::vector<int>&x):impl_(std::make_unique<Impl>(x)){} DynamicKth::~DynamicKth()=default;
void DynamicKth::insert(size_t i,int v){impl_->a.insert(impl_->a.begin()+i,v);} void DynamicKth::erase(size_t i){impl_->a.erase(impl_->a.begin()+i);} void DynamicKth::update(size_t i,int v){impl_->a[i]=v;}
int DynamicKth::kthLargest(size_t l,size_t r,size_t k) const { if(l>r||r>=impl_->a.size()||k==0||k>r-l+1) throw std::out_of_range("invalid query"); std::vector<int>x(impl_->a.begin()+l,impl_->a.begin()+r+1); std::nth_element(x.begin(),x.begin()+k-1,x.end(),std::greater<int>()); return x[k-1]; }
