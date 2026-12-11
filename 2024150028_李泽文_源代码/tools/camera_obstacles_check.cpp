#include "camera_obstacles.hpp"
#include <cassert>
#include <iostream>
using namespace campus;
int main(){
 CameraObstacles q;
 // Thin triangle wall, including non-box sloping geometry. No previous render is needed.
 q.setTriangles({{{-2,0,0},{2,0,0},{0,3,0},0}},{});
 assert(q.blocked({0,1,-2},{0,1,2}));
 assert(!q.blocked({3,1,-2},{3,1,2}));
 assert(!q.blocked({2.2f,0,-1},{2.2f,0,1}));
 assert(q.blocked({2.1f,0,-1},{2.1f,0,1},.2f));
 // A beam above the centre anchor still blocks the character's head.
 q.setTriangles({{{-2,1.5f,0},{2,1.5f,0},{2,2,0},0},{{-2,1.5f,0},{2,2,0},{-2,2,0},0}},{});
 Camera c{{0,1,-4},{0,1,1},radians(43)};
 assert(!q.safe(c,{0,0,1},1.6f));
 q.setTriangles({},{});assert(q.safe(c,{0,0,1},1.6f));
 // Geometry can change before a render pass and must take effect immediately.
 q.setTriangles({},{{{-2,0,0},{2,0,0},{0,3,0},0}});
 assert(q.blocked({0,1,-2},{0,1,2}));
 q.setTriangles({},{});assert(!q.blocked({0,1,-2},{0,1,2}));
 q.setTriangles({{{-2,0,0},{2,0,0},{0,3,0},0,0,true}},{});
 assert(!q.blocked({0,1,-2},{0,1,2})); // Transparent glazing does not hide the actor.
 assert(q.blocked({0,1,-2},{0,1,2},.2f)); // The camera still cannot travel through it.
 q.setTriangles({{{-2,1.18f,0},{2,1.18f,0},{2,1.23f,0},0},{{-2,1.18f,0},{2,1.23f,0},{-2,1.23f,0},0}},{});
 assert(!q.safe(c,{0,0,1},1.6f)); // A thin rail between sample rays still occludes the body silhouette.
 q.setTriangles({},{});q.addSolidBox(scaling({20,20,20}));
 assert(!q.safe(c,{},1.6f)); // Being entirely inside a solid is not an unobstructed camera.
 std::cout<<"Thin geometry, swept radius, multi-anchor visibility and current-frame geometry passed.\n";
}
