#include <algorithm>
#include <cmath>
#include <limits>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <sstream>
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif
#include "planning/reference_path_planner.hpp"
#include "scenario/agriculture_route_scenario.hpp"
#include "scenario/mining_haul_scenario.hpp"
#include "scenario/port_transport_scenario.hpp"
#include "scenario/ring_scenario.hpp"
#include "simulation/simulation_engine.hpp"

using sdc::scenario::ScenarioDefinition;
using sdc::domain::Pose2D;

static ScenarioDefinition scenarioFor(const std::string& id) {
  if (id == "ring_demo") return sdc::scenario::makeRingScenarioDefinition();
  if (id == "mining_haul") return sdc::scenario::makeMiningHaulScenarioDefinition();
  if (id == "port_transport") return sdc::scenario::makePortTransportScenarioDefinition();
  if (id == "agriculture_route") return sdc::scenario::makeAgricultureRouteScenarioDefinition();
  throw std::invalid_argument("unknown scenario: " + id);
}
static void pose(std::ostream& out, const Pose2D& p) {
  out << "{\"x\":" << p.x << ",\"y\":" << p.y << ",\"yaw\":" << p.yaw << ",\"z\":" << p.z << "}";
}
static void route(std::ostream& out, const std::vector<Pose2D>& points) {
  out << "[";
  for (std::size_t i=0;i<points.size();++i) {
    if(i) out << ",";
    pose(out,points[i]);
  }
  out << "]";
}
static ScenarioDefinition customScene(const std::string& path, const std::string& id) {
  std::ifstream in(path);
  std::string magic;
  if (!(in >> magic) || magic != "ROS2DriveScenarioV1") throw std::invalid_argument("invalid scenario header");
  ScenarioDefinition scene=scenarioFor(id);
  scene.road_network.lanes.clear(); scene.static_obstacles.clear();
  scene.default_mission=sdc::domain::Mission{};
  sdc::scenario::Lane lane; lane.id="route"; lane.speed_limit=scene.vehicle_constraints.maximum_speed;
  std::size_t n=0;
  if (!(in >> n) || n<2 || n>2000) throw std::invalid_argument("route count must be 2..2000");
  for(std::size_t i=0;i<n;++i) {
    Pose2D p;
    if (!(in >> p.x >> p.y) || !std::isfinite(p.x) || !std::isfinite(p.y) || std::abs(p.x)>1e6 || std::abs(p.y)>1e6) throw std::invalid_argument("invalid route point");
    if(i && std::hypot(p.x-lane.centerline.back().x,p.y-lane.centerline.back().y)<0.01) throw std::invalid_argument("duplicate consecutive points");
    lane.centerline.push_back(p);
  }
  for(std::size_t i=0;i+1<n;++i) lane.centerline[i].yaw=std::atan2(lane.centerline[i+1].y-lane.centerline[i].y,lane.centerline[i+1].x-lane.centerline[i].x);
  lane.centerline.back().yaw=lane.centerline[n-2].yaw;
  scene.initial_pose=lane.centerline.front();
  scene.road_network.lanes.push_back(lane); scene.default_route_lane_ids={"route"};
  if (!(in >> n) || n>2000) throw std::invalid_argument("invalid obstacle count");
  for(std::size_t i=0;i<n;++i) {
    sdc::domain::Obstacle o; o.id=std::to_string(i);
    if (!(in >> o.pose.x >> o.pose.y >> o.radius) || !std::isfinite(o.pose.x) || !std::isfinite(o.pose.y) || !std::isfinite(o.radius) || std::abs(o.pose.x)>1e6 || std::abs(o.pose.y)>1e6 || o.radius<=0 || o.radius>1000) throw std::invalid_argument("invalid obstacle");
    scene.static_obstacles.push_back(o);
  }
  std::string extra; if(in >> extra) throw std::invalid_argument("unexpected scenario data");
  scene.default_mission.id="custom-route"; scene.default_mission.speed_limit=scene.vehicle_constraints.maximum_speed;
  return scene;
}

// MVP-only conservative stop policy. Reuse the existing path planner and
// controller; do not alter legacy obstacle-avoidance experiments. The circular
// clearance is an intentionally conservative *simulation* approximation.
static constexpr double kMvpClearance = 2.4;
static double pointDistance(const Pose2D& a, const Pose2D& b) {
  return std::hypot(a.x-b.x,a.y-b.y);
}
static double segmentDistance(const Pose2D& p, const Pose2D& a, const Pose2D& b) {
  const double dx=b.x-a.x, dy=b.y-a.y, q=dx*dx+dy*dy;
  const double t=q>1e-9?std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/q,0.0,1.0):0.0;
  return std::hypot(p.x-a.x-t*dx,p.y-a.y-t*dy);
}
static double routeError(const Pose2D& p, const std::vector<Pose2D>& route) {
  double d=std::numeric_limits<double>::infinity();
  for(std::size_t i=1;i<route.size();++i) d=std::min(d,segmentDistance(p,route[i-1],route[i]));
  return d;
}
class MvpStopPlanner final : public sdc::planning::Planner {
 public:
  sdc::planning::PlanningResult plan(const sdc::planning::PlanningInput& input) override {
    auto nominal=input;
    nominal.obstacles.clear();
    auto result=planner_.plan(nominal);
    if(!result.success) return result;
    // Stop in advance if an inflated obstacle intersects the next portion
    // of the actual planned path. No real sensor/actuator assumptions.
    const double speed=std::abs(input.vehicle.velocity.linear);
    const double lookahead=std::max(6.0,3.0+speed*speed);
    double length=0.0;
    auto last=input.vehicle.pose;
    for(const auto& point:result.trajectory.points) {
      for(const auto& obstacle:input.obstacles) {
        if(segmentDistance(obstacle.pose,last,point.pose)<obstacle.radius+kMvpClearance) {
          result.success=false;
          result.trajectory.valid=false;
          result.trajectory.points.clear();
          result.reason="mvp_obstacle_blocking_route";
          return result;
        }
      }
      length+=pointDistance(last,point.pose);
      last=point.pose;
      if(length>=lookahead) break;
    }
    return result;
  }
 private:
  sdc::planning::ReferencePathPlanner planner_{{0.25,30.0,0.8,true}};
};
static const char* faultCode(sdc::domain::FaultCode code) {
  using C=sdc::domain::FaultCode;
  switch(code) {
    case C::kLocalizationLost:return "LOCALIZATION_LOST";
    case C::kPlanningFailed:return "PLANNING_FAILED";
    case C::kControlError:return "CONTROL_ERROR";
    case C::kVehicleError:return "VEHICLE_ERROR";
    case C::kInputTimeout:return "INPUT_TIMEOUT";
    case C::kPerceptionTimeout:return "PERCEPTION_TIMEOUT";
    case C::kEmergencyStop:return "EMERGENCY_STOP";
  }
  return "UNKNOWN";
}
static const char* severity(sdc::domain::FaultSeverity value) {
  using S=sdc::domain::FaultSeverity;
  switch(value) {
    case S::kInfo:return "INFO"; case S::kWarning:return "WARNING";
    case S::kError:return "ERROR"; case S::kFatal:return "FATAL";
  }
  return "UNKNOWN";
}
static const char* safetyAction(sdc::domain::FaultAction action) {
  using A=sdc::domain::FaultAction;
  switch(action) {
    case A::kReportOnly:return "REPORT_ONLY"; case A::kDegrade:return "DEGRADE";
    case A::kStop:return "STOP"; case A::kEmergencyStop:return "EMERGENCY_STOP";
  }
  return "UNKNOWN";
}
static void jsonString(std::ostream& out,const std::string& text) {
  out<<'"';
  for(unsigned char c:text) {
    if(c=='"'||c=='\\') out<<'\\'<<c;
    else if(c<32) out<<' ';
    else out<<c;
  }
  out<<'"';
}
int main(int argc, char** argv) {
  try {
    std::string id="port_transport", output="recording.json", custom;
    int steps=800;
    bool mvp=false;
    std::string fault="none";
    double fault_at=3.0;
    double dt=0.05;
    for(int i=1;i<argc;++i) {
      std::string a=argv[i];
      auto value=[&]() -> std::string {
        if(i+1>=argc) throw std::invalid_argument("missing value for "+a);
        return argv[++i];
      };
      if(a=="--mvp") mvp=true;
      else if(a=="--fault") fault=value();
      else if(a=="--fault-at") fault_at=std::stod(value());
      else if(a=="--scenario") id=value();
      else if(a=="--map") custom=value();
      else if(a=="--output") output=value();
      else if(a=="--steps") steps=std::stoi(value());
      else if(a=="--dt") dt=std::stod(value());
      else if(a=="--help") {
        std::cout << "ros2drive_sim --scenario ring_demo|port_transport|mining_haul|agriculture_route --steps 800 --dt 0.05 --output studio/recording.json\n";
        return 0;
      } else throw std::invalid_argument("unknown option: "+a);
    }
    if(steps<=0 || steps>1000000 || !std::isfinite(dt) || dt<=0 || dt>1)
      throw std::invalid_argument("invalid steps or dt");
    if(mvp && custom.empty()) throw std::invalid_argument("--mvp requires --map");
    if(fault!="none" && fault!="localization" && fault!="obstacle-feed" && fault!="estop")
      throw std::invalid_argument("unknown simulated fault");
    if(!std::isfinite(fault_at)||fault_at<0.1) throw std::invalid_argument("invalid fault time");
    auto scene=custom.empty()?scenarioFor(id):customScene(custom,id);
    id=scene.id;
    std::string reason;
    if(!sdc::scenario::validate(scene,reason))
      throw std::runtime_error("invalid scenario: "+reason);
    auto mission=scene.materializeDefaultMission(reason);
    if(mvp) {
      if(pointDistance(mission.route.front(),mission.route.back())<1.5)
        throw std::invalid_argument("MVP requires distinct start and goal (>= 1.5 m)");
      mission.speed_limit=1.5;
      mission.goal_tolerance=0.6;
    }
    std::unique_ptr<sdc::planning::Planner> planner;
    if(mvp) planner=std::make_unique<MvpStopPlanner>();
    else planner=std::make_unique<sdc::planning::ReferencePathPlanner>();
    auto engine=std::make_unique<sdc::simulation::SimulationEngine>(std::move(planner));
    engine->reset(scene.initial_pose.x,scene.initial_pose.y,scene.initial_pose.yaw);
    engine->setObstacles(scene.static_obstacles);
    if(!engine->setMission(mission)) throw std::runtime_error("mission rejected");
    std::ofstream out(output);
    if(!out) throw std::runtime_error("cannot open output: "+output);
    out << std::setprecision(9);
    out << "{\"format\":\"ROS2DriveStudioV1\",\"scenario\":\""<<id<<"\",\"dt\":"<<dt<<",\"lanes\":[";
    for(std::size_t i=0;i<scene.road_network.lanes.size();++i) {
      if(i)out<<",";
      const auto& lane=scene.road_network.lanes[i];
      out<<"{\"id\":\""<<lane.id<<"\",\"points\":";
      route(out,lane.centerline);
      out<<"}";
    }
    out << "],\"route\":";
    route(out,mission.route);
    out << ",\"obstacles\":[";
    for(std::size_t i=0;i<scene.static_obstacles.size();++i) {
      if(i)out<<",";
      out<<"{\"radius\":"<<scene.static_obstacles[i].radius<<",\"pose\":";
      pose(out,scene.static_obstacles[i].pose);
      out<<"}";
    }
    out << "],\"frames\":[";
    int count=0;
    bool injected=false;
    for(int i=0;i<steps;++i) {
      if(mvp && !injected && fault!="none" && engine->simulationTime()+dt>=fault_at) {
        if(fault=="localization") engine->setFaultInjection({false,true});
        else if(fault=="obstacle-feed") engine->setFaultInjection({true,false});
        else if(fault=="estop") engine->requestEmergencyStop(true);
        injected=true;
      }
      const auto result=engine->step(dt);
      const auto& vehicle=engine->vehicle();
      std::ostringstream frame;
      frame << std::setprecision(9);
      if(i)out<<",";
      frame<<"{\"t\":"<<engine->simulationTime()<<",\"pose\":";
      pose(frame,{vehicle.x(),vehicle.y(),vehicle.yaw(),0.0});
      frame<<",\"speed\":"<<vehicle.speed()<<",\"steering\":"<<vehicle.steer()
         <<",\"state\":"<<static_cast<int>(result.state)
         <<",\"planning_ok\":"<<(result.planning.success?"true":"false")
         <<",\"trajectory\":[";
      const auto& points=result.planning.trajectory.points;
      for(std::size_t j=0;j<points.size();++j) {
        if(j)frame<<",";
        pose(frame,points[j].pose);
      }
      frame<<"]";
      if(mvp) {
        const auto& runtime=engine->runtime();
        const auto& current=runtime.missions().current();
        const Pose2D actual{vehicle.x(),vehicle.y(),vehicle.yaw(),0.0};
        frame<<",\"mission_state\":"<<static_cast<int>(current?current->state:sdc::domain::MissionState::kPending)
             <<",\"goal_distance_m\":"<<pointDistance(actual,mission.route.back())
             <<",\"tracking_error_m\":"<<routeError(actual,mission.route)
             <<",\"target_speed\":"<<result.control.target_speed
             <<",\"brake\":"<<result.control.brake
             <<",\"safety_action\":";
        jsonString(frame,safetyAction(runtime.safety().lastAction()));
        frame<<",\"planning_reason\":";
        jsonString(frame,result.planning.reason);
        double clearance=std::numeric_limits<double>::infinity();
        for(const auto& obstacle:scene.static_obstacles)
          clearance=std::min(clearance,pointDistance(actual,obstacle.pose)-obstacle.radius-kMvpClearance);
        frame<<",\"clearance_m\":";
        if(std::isfinite(clearance)) frame<<clearance; else frame<<"null";
        frame<<",\"faults\":[";
        bool first=true;
        for(const auto& f:runtime.faults().faults()) {
          if(!f.active) continue;
          if(!first) frame<<",";
          first=false;
          frame<<"{\"code\":";
          jsonString(frame,faultCode(f.code));
          frame<<",\"severity\":";
          jsonString(frame,severity(f.severity));
          frame<<",\"message\":";
          jsonString(frame,f.message);
          frame<<"}";
        }
        frame<<"]";
      }
      frame<<"}";
      ++count;
      out<<frame.str();
#ifdef __EMSCRIPTEN__
      const auto payload=frame.str();
      EM_ASM({ if(Module.onFrame) Module.onFrame(UTF8ToString($0)); }, payload.c_str());
      if(mvp) {
        // Compute a local recording quickly; the UI owns playback timing.
        if(i%10==0) emscripten_sleep(1);
      } else emscripten_sleep(static_cast<unsigned>(dt*1000));
#endif
      if(mvp && std::abs(vehicle.speed())<0.05) {
        const auto& runtime=engine->runtime();
        const auto& current=runtime.missions().current();
        if((current && current->state==sdc::domain::MissionState::kSucceeded) ||
           runtime.safety().lastAction()>=sdc::domain::FaultAction::kStop) break;
      }
    }
    out << "]}\n";
    out.close();
    if(!out)throw std::runtime_error("write failed");
#ifdef __EMSCRIPTEN__
    EM_ASM({ if(Module.onDone) Module.onDone(); });
#endif
    std::cout<<"Wrote "<<count<<" frames to "<<output<<"\n";
  } catch(const std::exception& e) {
    std::cerr<<"ros2drive_sim: "<<e.what()<<"\n";
#ifdef __EMSCRIPTEN__
    EM_ASM({ if(Module.onFailure) Module.onFailure(UTF8ToString($0)); }, e.what());
#endif
    return 1;
  }
}
