/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>

Search::Search(Mothership &mothership)
    : mothership(mothership)
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{





}




void Search::setup(){

    n = mothership.getRobotCount();
    pos.assign(n,0);
    limit.assign(n, TETHER_LENGTH);
    debris.assign(n, std::vector<int>());
    sig.assign(n,0);
    key.assign(n, Key{0, 0, 0});
    alive.assign(n, false);
    frontier.clear();

for (int r = 0 ; r<n; ++r){
  pos[r] = mothership.getRobotPosition(r);


}
for(const Location &a : mothership.getAbysses()){
    if (a.robot >= 0 && a.robot < n && a.segment > pos[a.robot]){
      limit[a.robot] = std::min(limit[a.robot], a.segment - 1);
    }
  }
  for (int r = 0; r < n; ++r){
    if(pos[r] < limit[r]){
      alive[r] = true;
      key[r] = Key{0, pos[r], r};
      frontier.insert(key[r]);
        }
  }
}








int Search::countNear(int robot, int segment) const{
  const std::vector<int> &v = debris[robot];
  std::vector<int>::const_iterator low = std::lower_bound(v.begin(), v.end(), segment - SIGNAL_RANGE);
  std::vector<int>::const_iterator high = std::upper_bound(v.begin(), v.end(), segment + SIGNAL_RANGE);
  return static_cast<int>(high - low);

}



int Search::signalAt(int robot) const{



  int p = pos[robot];
  int s =  countNear(robot, p);
  if(n>1){
    int left = (robot - 1 + n) % n;
    int right = (robot + 1 ) % n;
    s+= countNear(left, p);
    if(right != left){
      s+= countNear(right, p);
    }

  }
  return s;
}


void Search::refresh(int robot){
  if(!alive[robot]){
    return;
  }
    if(robot != active ) frontier.erase(key[robot]);
    if(pos[robot] >= limit[robot]){
      alive[robot ]= false;
      return;
    }
    sig[robot] = signalAt(robot);
    key[robot] = Key{-sig[robot], pos[robot], robot};
    if(robot != active ) frontier.insert(key[robot]);


}



SearchResult Search::findShipwreck()
{
 setup();

    int cur = mothership.getActiveRobot();
    int chunkStart = 0;
    if(cur >= 0 && cur < n){
      chunkStart = pos[cur];
      if(alive[cur]){
        frontier.erase(key[cur]);
        active = cur;
      }
    }
    while(true){
      bool curOk = (cur >=0 && cur < n && alive[cur]);
      if(!curOk && frontier.empty()){
        break;
      }
    
      
      bool stay = false;
     if(curOk)
    {
      if (frontier.empty()){
        stay  = true; 
      }
      else{
        const Key best = *frontier.begin();
        int bestSig = -std::get<0>(best);
        int bestPos = std::get<1>(best);
        if(sig[cur] > bestSig){
          stay = true;
        }
     
      else if(sig[cur] == bestSig){
        stay = sig[cur] > 0   || pos[cur] - chunkStart < SWEEP_CHUNK || pos[cur] <= bestPos;

      }
    }
  }
    if(!stay){
      if(curOk){
        frontier.insert(key[cur]);
      }const Key best = *frontier.begin();
      cur = std::get<2>(best);
      frontier.erase(best);
      active = cur;
      mothership.switchToRobot(cur);
      chunkStart = pos[cur];

    }
    int maxSeg = std::min(MAX_SEGMENTS_PER_DRIVE, limit[cur] - pos[cur]);
    DriveResult res = mothership.driveActiveRobot(maxSeg);
    pos[cur] += res.segmentsMoved;
    if(res.reason == DriveStopReason::ShipwreckFound){
      return SearchResult{true, Location{cur, pos[cur]}};
    }
    if(res.reason == DriveStopReason::DebrisFound && (debris[cur].empty() || debris[cur].back() != pos[cur])){
      debris[cur].push_back(pos[cur]);
      if(n>1){
        refresh((cur-1 + n)% n);
        refresh((cur + 1)% n);
      }
    }
    refresh(cur);
  }






  return SearchResult{false, Location{}};
}
