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

#ifndef _agent_h_
#define _agent_h_

#include <pedsim/ped_agent.h>
#include <pedsim_simulator/element/scenarioelement.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <tf2_ros/transform_listener.h>
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

#ifndef Q_MOC_RUN
#include "rclcpp/rclcpp.hpp"
#include <QGraphicsRectItem> // TODO -remove qgraphics dependencies
#endif
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

// Forward Declarations
class AgentGroup;
class AgentStateMachine;
class Force;
class Waypoint;
class WaypointPlanner;

class Agent : public ScenarioElement, public Ped::Tagent
{
  Q_OBJECT

  // Constructor and Destructor
public:
  Agent();
  virtual ~Agent();

  // Signals
signals:
  void positionChanged(double x, double y) const;
  void velocityChanged(double x, double y) const;
  void accelerationChanged(double x, double y) const;
  void desiredForceChanged(double x, double y) const;
  void obstacleForceChanged(double x, double y) const;
  void socialForceChanged(double x, double y) const;
  void myForceChanged(double x, double y) const;
  void additionalForceChanged(QString name, double x, double y) const;
  void reachedWaypoint() const;
  void typeChanged(int type);
  void forceAdded(QString name);
  void forceRemoved(QString name);

  // Methods
public:
  // → waypoints
  const QList<Waypoint *> &getWaypoints() const;
  bool setWaypoints(const QList<Waypoint *> &waypointsIn);
  bool addWaypoint(Waypoint *waypointIn);
  bool removeWaypoint(Waypoint *waypointIn);

  Ped::Twaypoint *getCurrentDestination() const;
  bool needNewDestination() const;
  bool hasFollowFrame() const;
  bool getSingleGroup() const;

  // → group
  bool isInGroup() const;
  AgentGroup *getGroup() const;
  void setGroup(AgentGroup *groupIn);

  // → forces
  bool addForce(Force *forceIn);
  bool removeForce(Force *forceIn);

  // → waypoint planner
  AgentStateMachine *getStateMachine() const;

  // → waypoint planner
  WaypointPlanner *getWaypointPlanner() const;
  void setWaypointPlanner(WaypointPlanner *plannerIn);

  // → direction, forces, neighbors
public:
  Ped::Tvector getDesiredDirection() const;
  Ped::Tvector getWalkingDirection() const;
  Ped::Tvector getSocialForce() const;
  Ped::Tvector getObstacleForce() const;
  Ped::Tvector getMyForce() const;
  QList<const Agent *> getNeighbors() const;
  void disableForce(const QString &forceNameIn);
  void enableAllForces();
  uint64_t getLastTimeIteration() const;
  bool getIsStatic() const;
  double getOrientation() const;

  // → Ped::Tagent Overrides/Overloads
public:
  void updateState();
  void move(double h);
  Ped::Tvector desiredForce();
  Ped::Tvector socialForce() const;
  Ped::Tvector obstacleForce() const;
  Ped::Tvector myForce(Ped::Tvector desired) const;
  Ped::Twaypoint *getCurrentWaypoint() const;
  Ped::Twaypoint *updateDestination();
  void setPosition(double xIn, double yIn);
  void setX(double xIn);
  void setY(double yIn);
  void setType(Ped::Tagent::AgentType typeIn);
  void setRandom(bool randomIn);
  void setSingleGroupe(bool singleGroupIn);
  void setFollowFrame(QString followFrameIn);
  void setStaticAgent(bool staticAgentIn);
  void setOrientation(double orientationIn);
  bool checkIfFrozen();
  bool hasMovement();
  void setFrozenStatus(string status);

  // → VisibleScenarioElement Overrides/Overloads
public:
  virtual QPointF getVisiblePosition() const;
  virtual void setVisiblePosition(const QPointF &positionIn);
  QString toString() const;

  // Attributes
protected:
  // → state machine
  AgentStateMachine *stateMachine;

  // → waypoints
  QList<Waypoint *> destinations;
  Waypoint *currentDestination;

  // → group
  AgentGroup *group;

  // → force
  QList<Force *> forces;
  QStringList disabledForces;

  // → waypoint planner
  WaypointPlanner *waypointplanner;

  // → random waypoints
  bool isRandom;
  bool isSingleGroup;
  // → follow frame option
  QString followFrame;

  // → static agent
  bool isStaticAgent;

  // → static orientation
  double orientation;

  // → lastPosition for frozen checking
  geometry_msgs::msg::Point lastPosition;

  // → lastTimePosition is the time of last recorded position
  uint64_t lastTimePosition;

  // → lastTimeIteration is the time to control iterations
  uint64_t lastTimeIteration;

  // → frozenStatus string moving|possibly_frozen|frozen
  string frozenStatus;

  double frozenDiffPosition;

  uint16_t frozenDiffTime;

  static rclcpp::Node::SharedPtr ros_node_;
  static rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr guidance_broken_pub_;
  // transform variable
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  uint16_t simpleCounter;
};

#endif
