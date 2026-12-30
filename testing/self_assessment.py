#!/usr/bin/env python3
"""Local correctness smoke tests for T1--T4.

This is deliberately independent of the official grader: it checks interface
and common boundary cases, but cannot certify hidden performance thresholds.
Run from the repository root on Ubuntu 22.04.
"""
import pathlib, subprocess, tempfile, textwrap, sys

ROOT = pathlib.Path(__file__).resolve().parents[1]

def run(cmd, cwd=ROOT, timeout=120):
    print("$", " ".join(map(str, cmd)))
    return subprocess.run(cmd, cwd=cwd, timeout=timeout, check=True,
                          text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT).stdout

def build_static(problem):
    out = pathlib.Path(tempfile.mkdtemp(prefix=problem+"-build-"))
    run(["cmake", "-S", f"problems/{problem}", "-B", str(out), "-DCMAKE_BUILD_TYPE=Release"])
    run(["cmake", "--build", str(out), "-j2"])

def test_t1_t2():
    src = r'''
    #include <algorithm>
    #include <cassert>
    #include <cstdint>
    #include <random>
    #include <vector>
    #include "bipartite_matching.hpp"
    #include "dynamic_kth.hpp"
    int main() {
      std::mt19937 rng(7);
      for (int z=0; z<100; ++z) {
        int L=1+rng()%5,R=1+rng()%5; std::vector<Edge> e;
        for(int i=0;i<L;i++) for(int j=0;j<R;j++) if(rng()%2) e.push_back({(uint32_t)i,(uint32_t)j,(int64_t)(int(rng()%21)-10)});
        auto ans=BipartiteMatcher(L,R,e).maximumWeightMatching();
        std::vector<int> used(R,0); int64_t got=0; bool nonempty=e.empty();
        for(int i=0;i<L;i++) if(ans[i]>=0){int v=ans[i];assert(!used[v]); used[v]=1; bool ok=false; for(auto&x:e)if(x.left==i&&x.right==(uint32_t)v){got+=x.weight;ok=true;} assert(ok); nonempty=true;}
        int64_t best=e.empty()?0:INT64_MIN; for(unsigned mask=0;mask<(1u<<e.size())&&e.size()<20;mask++){std::vector<int> a(L),b(R);bool ok=1,any=0;int64_t w=0;for(size_t k=0;k<e.size();k++)if(mask>>k&1){if(a[e[k].left]||b[e[k].right])ok=0;a[e[k].left]=b[e[k].right]=1;w+=e[k].weight;any=1;}if(ok&&any)best=std::max(best,w);} if(!e.empty()) assert(nonempty&&got==best);
      }
      for(int z=0;z<50;z++){DynamicKth d({});std::vector<int>a;for(int q=0;q<200;q++){int op=rng()%4;if(op==0||a.empty()){int i=rng()%(a.size()+1),v=int(rng()%1000);d.insert(i,v);a.insert(a.begin()+i,v);}else if(op==1){int i=rng()%a.size();d.erase(i);a.erase(a.begin()+i);}else if(op==2){int i=rng()%a.size(),v=int(rng()%1000);d.update(i,v);a[i]=v;}else{int l=rng()%a.size(),r=l+rng()%(a.size()-l),k=1+rng()%(r-l+1);auto b=a;std::sort(b.begin()+l,b.begin()+r+1,std::greater<int>());assert(d.kthLargest(l,r,k)==b[l+k-1]);}}}
    }
    '''
    d = pathlib.Path(tempfile.mkdtemp()); f=d/'smoke.cpp'; f.write_text(src)
    run(["g++","-std=c++17","-O2",f"-I{ROOT/'problems/T1_bipartite_matching/include'}",f"-I{ROOT/'problems/T2_dynamic_kth/include'}",str(f),str(ROOT/'problems/T1_bipartite_matching/src/bipartite_matching.cpp'),str(ROOT/'problems/T2_dynamic_kth/src/dynamic_kth.cpp'),"-o",str(d/'smoke')])
    run([str(d/'smoke')]); print("T1/T2 randomized smoke: PASS")

def main():
    test_t1_t2()
    build_static("T3_signal_identification")
    print("T3 compile: PASS")
    try:
        run(["bash","-lc","source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select t4_realtime_estimation"], timeout=300)
        print("T4 ROS build: PASS")
    except (FileNotFoundError, subprocess.CalledProcessError):
        print("T4 ROS build: unavailable or failed", file=sys.stderr); return 2
    print("Local smoke tests passed; hidden performance/accuracy thresholds still require official grading.")

if __name__ == '__main__': sys.exit(main())
