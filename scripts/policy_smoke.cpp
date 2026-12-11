#include "inference_runtime.hpp"
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <cmath>
#include <iostream>
int main(int argc, char** argv) {
 try {
  std::string root;
  if(argc>1) root=argv[1];
  else {
   auto base=YAML::LoadFile(std::string(POLICY_DIR)+"/go2/base.yaml")["go2"];
   root=std::string(POLICY_DIR)+"/go2/"+base["policy_config"].as<std::string>();
  }
  auto configs=YAML::LoadFile(root+"/config.yaml");
  auto cfg=configs.begin()->second;
  int n=cfg["num_observations"].as<int>(), a=cfg["num_of_dofs"].as<int>();
  auto model=InferenceRuntime::ModelFactory::load_model(root+"/"+cfg["model_name"].as<std::string>());
  if(!model) return 1;
  std::vector<float> obs(n,0); obs.at(5)=-1;
  std::vector<float> out;
  for(int i=0;i<100;i++) out=model->forward({obs});
  auto t=std::chrono::steady_clock::now();
  for(int i=0;i<1000;i++) {
   out=model->forward({obs});
   if(out.size()!=static_cast<size_t>(a)) throw std::runtime_error("wrong action size");
   for(float v:out) if(!std::isfinite(v)) throw std::runtime_error("non-finite action");
   for(int j=0;j<a;j++) obs.at(n-a+j)=out[j];
  }
  double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count()/1000;
  std::cout<<"PASS: "<<n<<" observations -> "<<out.size()<<" finite actions; 1000 iterations, mean "<<ms<<" ms\nActions:";
  for(float v:out) std::cout<<" "<<v;
  std::cout<<std::endl;
 } catch(const std::exception& e) { std::cerr<<e.what()<<std::endl; return 1; }
}
