from pathlib import Path
import ast, copy, queue, threading, time, types, subprocess
import sys
root=Path(sys.argv[1])
cli=root/'industrial_robot_client'
ut=(root/'industrial_utils/src/utils.cpp').read_text()
cc=(cli/'src/utils.cpp').read_text()
# Compile just the original pure comparison functions, suppressing ROS logging.
Path('pure.cpp').write_text('''#include <algorithm>
#include <limits>
#include "industrial_robot_client/utils.h"
#define RCLCPP_ERROR_STREAM(...) ((void)0)
namespace industrial_utils {
bool isSame(const std::vector<std::string>&,const std::vector<std::string>&);
'''+ut[ut.index('bool isSimilar'):ut.index('bool findChainJointNames')]+'}\n'+cc[cc.index('#include <cmath>'):]+'''
int main(){
auto nan=std::numeric_limits<double>::quiet_NaN();
using industrial_robot_client::utils::isWithinRange;
std::cout<<std::boolalpha<<"map NaN vs target="<<isWithinRange({"j1"},{nan},{"j1"},{1.0},0.01)
 <<" finite (0.25 vs 1.0)="<<isWithinRange({"j1"},{0.25},{"j1"},{1.0},0.01)<<"\\n";
}
''')
subprocess.run(['g++','-std=c++17','-I'+str(cli/'include'),'pure.cpp','-o','./check-pure'],check=True)
subprocess.run(['./check-pure'],check=True)
# Use original simulator functions, with plain Python message and time substitutes.
src=(root/'industrial_robot_simulator/industrial_robot_simulator').read_text()
classes=[n for n in ast.parse(src).body if isinstance(n,ast.ClassDef)]
classes[1].bases=[]
class Duration:
 def __init__(self,seconds=0): self.nanoseconds=round(seconds*1e9)
 @classmethod
 def from_msg(cls,msg): return msg
 def to_msg(self): return self
def JointTrajectoryPoint():return types.SimpleNamespace(positions=[],velocities=[],time_from_start=Duration())
exec(compile(ast.Module(classes,type_ignores=[]),'sim','exec'))
class Node:
 def get_logger(self): return self
 def debug(self,*a):pass
 def error(self,*a):print('ERROR',a)
sim=IndustrialRobotSimulatorNode.__new__(IndustrialRobotSimulatorNode)
sim.get_logger=lambda: Node()
ctrl=sim.motion_ctrl=MotionControllerSimulator(Node(),1,[0.0],update_rate=100)
pt=JointTrajectoryPoint();pt.positions=[1.0];pt.time_from_start=Duration(0.35)
ctrl.add_motion_waypoint(pt)
deadline=time.monotonic()+1
while not ctrl.get_joint_positions()[0] and time.monotonic()<deadline: time.sleep(0.005)
print('at time of cancel position=',ctrl.get_joint_positions(),'reported in_motion=',ctrl.is_in_motion())
sim.trajectory_callback(types.SimpleNamespace(points=[]))
time.sleep(0.42)
print('position after cancel=',ctrl.get_joint_positions())
