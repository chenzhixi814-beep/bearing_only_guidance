#include "bearing_only_guidance_core/runtime/event_runner.hpp"
int main(int argc,char **argv) {
 return bog::runtime::run_events(argc,argv,std::cin,std::cout,std::cerr);
}
