/*
 * STUDENT CODE - EDIT THIS FILE
 * Keep the class name and required interface.
 * Otherwise, add or change any data members or
 * member functions.
 */

#pragma once
#include <set>
#include <tuple>
#include <vector>

#include "mothership.h"
#include "seafloor_survey.h"

// #include "examples/robot_selector.h" // EXAMPLE

class Search
{
public:
  explicit Search(Mothership &mothership); // REQUIRED

  SearchResult findShipwreck(); // REQUIRED

private:
  Mothership &mothership; // REQUIRED

  SeafloorSurvey seafloorSurvey; // OPTIONAL

  using Key = std::tuple<int, int, int>; 
  const int SWEEP_CHUNK = 300; 

  int n = 0;
  int active = -1;
   std::vector<int> pos;

   std::vector<int> limit;

   std::vector<std::vector<int>> debris; 

   std::vector<int> sig;

   std::vector<Key> key;


   std::vector<bool> alive;
   std::set<Key> frontier;

   void setup();
  int countNear(int robot, int segment) const;
  int signalAt(int robot) const;
  void refresh (int robot);
  // int robotsExplored = 0; // EXAMPLE
  // RobotSelector robotSelector; // EXAMPLE

  // bool isReachable(int robot) const; // EXAMPLE
};
