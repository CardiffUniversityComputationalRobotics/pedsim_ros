/**
 * Copyright 2014 Social Robotics Lab, University of Freiburg
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *    # Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *    # Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *    # Neither the name of the University of Freiburg nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * \author Billy Okal <okal@cs.uni-freiburg.de>
 * \author Sven Wehner <mail@svenwehner.de>
 */

#include <pedsim_simulator/agentstatemachine.hpp>
#include <pedsim_simulator/config.hpp>
#include <pedsim_simulator/element/agent.hpp>
#include <pedsim_simulator/element/waypoint.hpp>
#include <pedsim_simulator/force/force.hpp>
#include <pedsim_simulator/scene.hpp>
#include <pedsim_simulator/waypointplanner/waypointplanner.hpp>
#include <pedsim_simulator/element/areawaypoint.hpp>
#include <tf2_ros/transform_listener.h>
#include "geometry_msgs/msg/transform_stamped.hpp"

rclcpp::Node::SharedPtr Agent::ros_node_ = nullptr;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr Agent::guidance_broken_pub_ = nullptr;

Agent::Agent()
{
  // initialize
  Ped::Tagent::setType(Ped::Tagent::ADULT);
  Ped::Tagent::setForceFactorObstacle(CONFIG.forceObstacle);
  forceSigmaObstacle = CONFIG.sigmaObstacle;
  Ped::Tagent::setForceFactorSocial(CONFIG.forceSocial);
  // waypoints
  currentDestination = nullptr;
  waypointplanner = nullptr;
  // state machine
  stateMachine = new AgentStateMachine(this);
  // group
  group = nullptr;
  // random option
  isRandom = 0;
  isSingleGroup = 0;

  // static agents option
  isStaticAgent = 0;
  // follow frame option
  followFrame = "";
  // frozenStatus to know if agent is frozen
  frozenStatus = "moving";

  lastTimeIteration = 0;
  frozenDiffPosition = 0.25;
  frozenDiffTime = 2;
  simpleCounter = 0;
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf_buffer_ =
      std::make_unique<tf2_ros::Buffer>(clock);
  tf_listener_ =
      std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  if (!ros_node_)
  {
    ros_node_ = rclcpp::Node::make_shared("pedsim_agent_node");
    guidance_broken_pub_ = ros_node_->create_publisher<std_msgs::msg::Bool>(
        "/guidance_connection_broken", 10);
  }
}

Agent::~Agent()
{
  // clean up
  foreach (Force *currentForce, forces)
  {
    delete currentForce;
  }
}

/// Calculates the desired force. Same as in lib, but adds graphical
/// representation
Ped::Tvector Agent::desiredForce()
{
  Ped::Tvector force;
  if (!disabledForces.contains("Desired"))
    force = Tagent::desiredForce();

  // inform users
  emit desiredForceChanged(force.x, force.y);

  return force;
}

/// Calculates the social force. Same as in lib, but adds graphical
/// representation
Ped::Tvector Agent::socialForce() const
{
  Ped::Tvector force;
  if (!disabledForces.contains("Social"))
    force = Tagent::socialForce();

  // inform users
  emit socialForceChanged(force.x, force.y);

  return force;
}

/// Calculates the obstacle force. Same as in lib, but adds graphical
/// representation
Ped::Tvector Agent::obstacleForce() const
{
  Ped::Tvector force;
  if (!disabledForces.contains("Obstacle"))
    force = Tagent::obstacleForce();

  // inform users
  emit obstacleForceChanged(force.x, force.y);

  return force;
}

Ped::Tvector Agent::myForce(Ped::Tvector desired) const
{
  // run additional forces
  Ped::Tvector forceValue;
  foreach (Force *force, forces)
  {
    
    // const QString name = force->getName();
    // skip disabled forces
    if (disabledForces.contains(force->getName()))
    {
      // update graphical representation
      emit additionalForceChanged(force->getName(), 0, 0);
      continue;
    }

    // add force to the total force
    Ped::Tvector currentForce = force->getForce(desired);

    // if (name.startsWith("Group")) {
    //   RCLCPP_INFO(rclcpp::get_logger("pedsim"),
    //     "[myForce] agent %d %s -> (%.4f, %.4f)",
    //     this->getId(), name.toStdString().c_str(), currentForce.x, currentForce.y);
    // }

    // → sanity checks
    if (!currentForce.isValid())
    {
      RCLCPP_DEBUG(rclcpp::get_logger(""), "Invalid Force: %s",
                   force->getName().toStdString().c_str());
      currentForce = Ped::Tvector();
    }
    forceValue += currentForce;

    // update graphical representation
    emit additionalForceChanged(force->getName(), currentForce.x,
                                currentForce.y);
  }

  // RCLCPP_INFO(rclcpp::get_logger("pedsim"),
  //   "[myForce] agent %d SUM -> (%.4f, %.4f)",
  //   this->getId(), forceValue.x, forceValue.y);
  // inform users
  emit myForceChanged(forceValue.x, forceValue.y);

  return forceValue;
}

Ped::Twaypoint *Agent::getCurrentDestination() const
{
  return currentDestination;
}

Ped::Twaypoint *Agent::updateDestination()
{
  // assign new destination
  try
  {
    if (!destinations.isEmpty() && !hasFollowFrame())
    {
      if (currentDestination != nullptr)
      {
        // cycle through destinations
        Waypoint *previousDestination = destinations.takeFirst();
        destinations.append(previousDestination);
      }

      if (isRandom == 0 and frozenStatus != "frozen")
      {
        currentDestination = destinations.first();
        // ROS_INFO_STREAM("Destination [" << currentDestination->getName().toStdString() << "] for agent [" << id << "]");
      }
      else
      {
        int iRandomWaypoint = (rand() % static_cast<int>(destinations.size()));
        // ROS_INFO_STREAM("Random destination agent [" << id << "] reached destination.");
        // ROS_INFO_STREAM("Random destination number selected [" << iRandomWaypoint << "] for agent.");
        currentDestination = destinations.at(iRandomWaypoint);
      }
      // currentDestination = destinations.first();
    }
    else if (hasFollowFrame())
    {
      // ros::Time now = ros::Time::now();
      geometry_msgs::msg::TransformStamped tfTransform;

      try
      {
        tfTransform = tf_buffer_->lookupTransform(
            "odom", followFrame.toStdString(),
            tf2::TimePointZero, tf2::durationFromSec(3.0));
      }
      catch (const tf2::TransformException &ex)
      {
        RCLCPP_INFO_STREAM(
            rclcpp::get_logger(""), "Could not transform " << followFrame.toStdString() << " to odom: " << ex.what());
        return nullptr;
      }

      const QString id = "followframe";
      const double x = tfTransform.transform.translation.x;
      const double y = tfTransform.transform.translation.y;
      const double r = 0.25;
      // TODO - make the setting of waypoint behavior optional,
      // and default to SIMPLE.

      // RCLCPP_INFO_STREAM(rclcpp::get_logger(""), "x is [" << x << "]");
      // RCLCPP_INFO_STREAM(rclcpp::get_logger(""), "y is [" << y << "]");
      int b = 0;
      simpleCounter += 1;

      if (simpleCounter == 35)
      {
        b = 2;
      }

      // RCLCPP_INFO_STREAM(rclcpp::get_logger(""), "simple counter [" << simpleCounter << "]");
      // RCLCPP_INFO_STREAM(rclcpp::get_logger(""), "b [" << b << "]");

      AreaWaypoint *w = new AreaWaypoint(id, x, y, r);
      w->setBehavior(static_cast<Ped::Twaypoint::Behavior>(b));
      SCENE.addWaypoint(w);

      currentDestination = SCENE.getWaypointByName("followframe");

      // TODO: finish to add destination config
      // currentDestination = Waypoint
    }
  }
  catch (const std::exception &e)
  {
  }

  return currentDestination;
}

void Agent::updateState()
{
  // check state
  stateMachine->doStateTransition();
}

void Agent::move(double h)
{

  if (this->isStaticAgent)
  {
    this->disableForce("Social");
    this->disableForce("Random");
    this->disableForce("GroupCoherence");
    this->disableForce("GroupGaze");
    this->disableForce("GroupRepulsion");
  }

  if (getType() == Ped::Tagent::ROBOT)
  {
    if (CONFIG.robot_mode == RobotMode::TELEOPERATION)
    {
      // NOTE: Moving is now done by setting x, y position directly in
      // simulator.cpp
      // Robot's vx, vy will still be set for the social force model to work
      // properly wrt. other agents.

      // FIXME: This is a very hacky way of making the robot "move" (=update
      // position in hash tree) without actually moving it
      const double vx = getvx();
      const double vy = getvy();

      setvx(0);
      setvy(0);
      Ped::Tagent::move(h);
      setvx(vx);
      setvy(vy);
    }
    else if (CONFIG.robot_mode == RobotMode::CONTROLLED)
    {
      if (SCENE.getTime() >= CONFIG.robot_wait_time)
      {
        Ped::Tagent::move(h);
      }
    }
    else if (CONFIG.robot_mode == RobotMode::SOCIAL_DRIVE)
    {
      Ped::Tagent::setForceFactorSocial(CONFIG.forceSocial * 0.7);
      Ped::Tagent::setForceFactorObstacle(35);
      Ped::Tagent::setForceFactorDesired(4.2);

      Ped::Tagent::setVmax(1.6);
      Ped::Tagent::SetRadius(0.4);
      Ped::Tagent::move(h);
    }
  }
  else
  {
    if (this->isStaticAgent)
    {
      Ped::Tagent::move(0);
    }
    else
    {

      Ped::Tagent::setFollower(hasFollowFrame());
      Ped::Tagent::move(h);
      if (this->follower && this->guidanceBroken)
      {
        std_msgs::msg::Bool msg;
        msg.data = true;
        guidance_broken_pub_->publish(msg);
      }
    }
  }

  if (getType() == Ped::Tagent::ELDER)
  {
    // Old people slow!
    Ped::Tagent::setVmax(1.4);
    Ped::Tagent::setForceFactorDesired(1);
  }

  // inform users
  emit positionChanged(getx(), gety());
  emit velocityChanged(getvx(), getvy());
  emit accelerationChanged(getax(), getay());
}

const QList<Waypoint *> &Agent::getWaypoints() const { return destinations; }

bool Agent::setWaypoints(const QList<Waypoint *> &waypointsIn)
{
  destinations = waypointsIn;
  return true;
}

bool Agent::addWaypoint(Waypoint *waypointIn)
{
  destinations.append(waypointIn);
  return true;
}

bool Agent::removeWaypoint(Waypoint *waypointIn)
{
  const int removeCount = destinations.removeAll(waypointIn);

  return (removeCount > 0);
}

bool Agent::needNewDestination() const
{
  if (waypointplanner == nullptr)
    return (!destinations.isEmpty());
  else
  {
    // ask waypoint planner
    return waypointplanner->hasCompletedDestination();
  }
}

bool Agent::hasFollowFrame() const
{
  return followFrame != "";
}

bool Agent::getSingleGroup() const{
  return isSingleGroup;
}

Ped::Twaypoint *Agent::getCurrentWaypoint() const
{
  // sanity checks
  if (waypointplanner == nullptr)
    return nullptr;

  // ask waypoint planner
  return waypointplanner->getCurrentWaypoint();
}

bool Agent::isInGroup() const { return (group != nullptr); }

AgentGroup *Agent::getGroup() const { return group; }

void Agent::setGroup(AgentGroup *groupIn) { group = groupIn; }

bool Agent::addForce(Force *forceIn)
{
  forces.append(forceIn);

  // inform users
  emit forceAdded(forceIn->getName());

  // report success
  return true;
}

bool Agent::removeForce(Force *forceIn)
{
  int removeCount = forces.removeAll(forceIn);

  // inform users
  emit forceRemoved(forceIn->getName());

  // report success if a Behavior has been removed
  return (removeCount >= 1);
}

AgentStateMachine *Agent::getStateMachine() const { return stateMachine; }

WaypointPlanner *Agent::getWaypointPlanner() const { return waypointplanner; }

void Agent::setWaypointPlanner(WaypointPlanner *plannerIn)
{
  waypointplanner = plannerIn;
}

QList<const Agent *> Agent::getNeighbors() const
{
  // upcast neighbors
  QList<const Agent *> output;
  for (const Ped::Tagent *neighbor : neighbors)
  {
    const Agent *upNeighbor = dynamic_cast<const Agent *>(neighbor);
    if (upNeighbor != nullptr)
      output.append(upNeighbor);
  }

  return output;
}

void Agent::disableForce(const QString &forceNameIn)
{
  // disable force by adding it to the list of disabled forces
  disabledForces.append(forceNameIn);
}

void Agent::enableAllForces()
{
  // remove all forces from disabled list
  disabledForces.clear();
}

void Agent::setPosition(double xIn, double yIn)
{
  // call super class' method
  Ped::Tagent::setPosition(xIn, yIn);

  // inform users
  emit positionChanged(xIn, yIn);
}

void Agent::setX(double xIn) { setPosition(xIn, gety()); }

void Agent::setY(double yIn) { setPosition(getx(), yIn); }

void Agent::setType(Ped::Tagent::AgentType typeIn)
{
  // call super class' method
  Ped::Tagent::setType(typeIn);

  // inform users
  emit typeChanged(typeIn);
}

// random method for random waypoints
void Agent::setRandom(bool randomIn)
{
  isRandom = randomIn;
}

void Agent::setSingleGroupe(bool singleGroupIn)
{
  isSingleGroup = singleGroupIn;
}

// follow method so agents follow an specific frame in ROS
void Agent::setFollowFrame(QString followFrameIn)
{
  followFrame = followFrameIn;
}

void Agent::setStaticAgent(bool staticAgentIn)
{
  isStaticAgent = staticAgentIn;
}

void Agent::setOrientation(double orientationIn)
{
  orientation = orientationIn;
}

Ped::Tvector Agent::getDesiredDirection() const
{
  return desiredforce;
}

Ped::Tvector Agent::getWalkingDirection() const { return v; }

Ped::Tvector Agent::getSocialForce() const { return socialforce; }

Ped::Tvector Agent::getObstacleForce() const { return obstacleforce; }

Ped::Tvector Agent::getMyForce() const { return myforce; }

QPointF Agent::getVisiblePosition() const { return QPointF(getx(), gety()); }

void Agent::setVisiblePosition(const QPointF &positionIn)
{
  // check and apply new position
  if (positionIn != getVisiblePosition())
    setPosition(positionIn.x(), positionIn.y());
}

QString Agent::toString() const
{
  return tr("Agent %1 (@%2,%3)").arg(getId()).arg(getx()).arg(gety());
}

uint64_t Agent::getLastTimeIteration() const
{
  return lastTimeIteration;
}

bool Agent::getIsStatic() const
{
  return isStaticAgent;
}

double Agent::getOrientation() const
{
  return orientation;
}

bool Agent::hasMovement()
{
  double deltaPositionX = abs(Ped::Tagent::getPosition().x - lastPosition.x);
  double deltaPositionY = abs(Ped::Tagent::getPosition().y - lastPosition.y);

  if (deltaPositionX <= frozenDiffPosition and deltaPositionY <= frozenDiffPosition)
  {
    return false;
  }
  return true;
}

// → method to check if agent is stuck in a space
bool Agent::checkIfFrozen()
{
  lastTimeIteration = SCENE.getTime();
  if (hasMovement())
  {
    frozenStatus = "moving";
    lastTimePosition = SCENE.getTime();
    lastPosition.x = Ped::Tagent::getPosition().x;
    lastPosition.y = Ped::Tagent::getPosition().y;
    return false;
  }
  else
  {
    if (frozenStatus == "moving")
    {
      frozenStatus = "possibly_frozen";
      lastTimePosition = SCENE.getTime();
      return false;
    }
    else
    {
      if (frozenStatus == "possibly_frozen")
      {
        if ((SCENE.getTime() - lastTimePosition) > frozenDiffTime)
        {
          frozenStatus = "frozen";
          return true;
        }
        else
        {
          return false;
        }
      }
      else
      {
        return true;
      }
    }
  }
}

void Agent::setFrozenStatus(string status)
{
  frozenStatus = status;
  return;
}