//Will include Eigen via CMake in future commit
#include <Eigen/Dense>
#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/Mouse.hpp>
#include <webots/Camera.hpp>
#include <webots/Supervisor.hpp>
#include <thread>
#include <mutex>
#include <queue>
#include <cmath>
#include <vector>


using namespace webots;

//Use mutex to ensure thread safety
std::queue<Eigen::Vector3d> trajectoryQueue;
std::mutex queueMutex;

//Use inverse perspective projection to map 2d pixel space to 3d Cartesian coordinates
void mouseToCartesian(Robot* robot, int timestep,Mouse* mouse, Camera* camera, Node* cameraNode)
{
  while(robot->step(timestep) !=-1)
  {
    //get the coordinates of the camera
    const double* pos = cameraNode->getField("translation")->getSFVec3f();
    Eigen::Vector3d camPos(pos[0], pos[1], pos[2]);
    
    const double* rot = cameraNode->getField("rotation")->getSFVec3f();
    Eigen::Vector3d axis(rot[0], rot[1], rot[2]);
    double theta = rot[3];
    axis.normalize();
    //Get the camera's rotation matrix
    Eigen::Matrix3d R = Eigen::AngleAxisd(theta,axis).toRotationMatrix();
    
    MouseState ms = mouse->getState();
    int x = ms.u;
    int y = ms.v;
    
    //Camera properties
    int w = camera->getWidth();
    int h = camera->getHeight();
    double fov = camera->getFov();
    double aspect = (1.0 * w) / h;
    double tanFov = std::tan(fov * 0.5);
    
    //normalize coordinates by fov
    double xn = (2.0*x) / w - 1.0;
    double yn = 1-(2.0*y) / h;
    
    Eigen::Vector3d camV(xn*aspect*tanFov, yn*tanFov,-1.0);
    camV.normalize();
    
    Eigen::Vector3d mouseV = R * camV;
    
    std::lock_guard<std::mutex> lock(queueMutex);
    trajectoryQueue.push(mouseV);
    //Limit queue size
    if(trajectoryQueue.size()>10)
    {
      trajectoryQueue.pop();
    }
  }
}

//Calculate and set joint positions
//Will replace with full inverse dynamics calculations
std::vector<double> inverseKinematics(Eigen::Vector3d& targetPos)
{
  std::vector<double> joints(6,0.0);
  //Using placeholder values for now to test mouse functionality
  //Will implement IK in next commit
  
  //rotate the base
  joints[0] = std::atan2(targetPos.y(),targetPos.x());
  joints[1] = std::atan2(targetPos.z(), std::hypot(targetPos.x(),targetPos.y()));
  
  return joints;
}

int main()
{
  Robot robot;
  int timestep = 32;
  
  //Get the motors
  std::vector<Motor*> motors;
  for(int i=1;i<=6;i++)
  {
    //Register motors by id string
    motors.push_back(robot.getMotor("joint" + std::to_string(i)));
    //Set each motor to "rest" position
    motors.back()->setPosition(0.0);
  }
  
  //Mouse setup
  Mouse* mouse = robot.getMouse();
  mouse->enable(timestep);
  
  //Camera & camNode setup
  Camera* camera = robot.getCamera("camera");
  camera->enable(timestep);
  Supervisor supervisor;
  Node* camNode = supervisor.getFromDef("CAMERA");
  //Launch thread to read mouse coords
  std::thread mouseThread(mouseToCartesian,&robot, timestep,mouse,camera,camNode);
  
  //Target and Current joint positions
  std::vector<double> targetJoints;
  std::vector<double> currentJoints(6,0.0);
  
  //Maximum angular speed in radians
  double omegaMax = 0.03;
  
  while(robot.step(timestep) !=-1)
  {
    Eigen::Vector3d targetPos;
    
    //lock trajectoryQueue
    std::lock_guard<std::mutex> lock(queueMutex);
    {
      if(!trajectoryQueue.empty())
      {
        targetPos = trajectoryQueue.front();
        trajectoryQueue.pop();
      }else{continue;}
    }
    targetJoints = inverseKinematics(targetPos);
    for(int i=0; i<6; i++)
    {
      double delta = targetJoints[i] - currentJoints[i];
      if(std::abs(delta) > omegaMax)
      {
        delta = (delta > 0 ? 1 : -1) * omegaMax;
      }
      currentJoints[i]+=delta;
      motors[i]->setPosition(currentJoints[i]);
    }
  }
  //Cleanup
  mouseThread.join();
}


