#include "target_overlay.hpp"
#include "hand_display.hpp"
#include <QApplication>
#include <cassert>
#include <iostream>
#include <vector>

int main(int argc,char** argv){
  QApplication app(argc,argv);
  QJsonObject data{{"frame","base_link"},{"source","/v3/hand_requested_target"},{"session_started",10.},
    {"updated",10.1},{"active",true},{"target",QJsonObject{{"received_monotonic",10.1},
    {"position_m",QJsonArray{.2,-.1,.8}},{"quaternion_xyzw",QJsonArray{0,0,std::sqrt(.5),std::sqrt(.5)}}}}};
  std::vector<unsigned char> pixels(640*400*4,0);
  QImage image(pixels.data(),640,400,640*4,QImage::Format_RGBA8888);image.fill(QColor("#131923"));
  const QImage blank=image.copy();auto markers=target_display::make(data,10.1);
  auto clip=Ogre::Matrix4::IDENTITY;
  assert(target_overlay::paint(image,markers,clip,true));
  // Check delivered RGBA bytes, not just creation of Marker messages.
  const int x=384,y=220;
  assert(pixels[(y*640+x)*4]>180&&pixels[(y*640+x)*4+1]>100);
  assert(image.pixelColor(x,y)!=blank.pixelColor(x,y));
  QPointF tip;assert(target_overlay::project(markers.markers[1].points[1],clip,image,tip));
  assert(std::abs(tip.x()-384)<.01&&std::abs(tip.y()-196)<.01); // rotated X points up
  if(argc>1)assert(image.save(argv[1]));
  for(auto m:{target_display::make(data,10.3),target_display::make(data,10.1,11.)}){
    image.fill(QColor("#131923"));assert(!target_overlay::paint(image,m,clip,true));assert(image==blank);
  }
  image.fill(QColor("#131923"));assert(!target_overlay::paint(image,markers,clip,false));assert(image==blank);
  auto hidden=clip;hidden[3][3]=-1;
  assert(!target_overlay::paint(image,markers,hidden,true));
  auto moved=clip;moved[0][3]=.1;assert(target_overlay::paint(image,markers,moved,true));
  assert(image.pixelColor(416,220).red()>180); // camera/base transform affects projection
  auto execution=data;execution["source"]="/v3/hand_target";
  auto outside=data["target"].toObject();outside["position_m"]=QJsonArray{3.,0.,.8};
  auto offscreen=data;offscreen["target"]=outside;offscreen["execution"]=execution;
  image.fill(QColor("#131923"));
  assert(!target_overlay::paint(image,target_display::make(offscreen,10.1),clip,true));
  assert(image.pixelColor(384,220).green()>200); // request is outside, execution remains visible
  data["active"]=false;image.fill(QColor("#131923"));
  assert(!target_overlay::paint(image,target_display::make(data,10.1),clip,true));assert(image==blank);
  QJsonArray names{"finger11","finger12","finger21","finger31","finger41","finger51","finger13","finger22","finger32","finger42","finger52"};
  QJsonArray positions;for(int i=0;i<11;i++)positions.append(.1*i);
  QJsonObject hand{{"mode","fake"},{"source","simulation"},{"active",true},{"session_started",9.},
    {"updated",10.},{"input_received",10.},{"joint_names",names},{"position",positions}};
  QJsonObject scene{{"mode","fake"},{"target_session_started",9.}};
  auto q=hand_display::simulated(hand,scene,10.01);assert(q.size()==11);assert(q.at("DH_finger21")==.2);
  assert(hand_display::simulated(hand,scene,10.081).empty());
  assert(hand_display::simulated(hand,scene,9.99).empty());
  scene["mode"]="hardware";assert(hand_display::simulated(hand,scene,10.01).empty());
  scene["mode"]="fake";scene["target_session_started"]=11.;assert(hand_display::simulated(hand,scene,10.01).empty());
  scene["target_session_started"]=9.;hand["active"]=false;assert(hand_display::simulated(hand,scene,10.01).empty());
  hand["active"]=true;names[0]="joint_1";hand["joint_names"]=names;assert(hand_display::simulated(hand,scene,10.01).empty());
  std::cout<<"PASS: projected target pixels, rotation, expiry, release, camera/base transform; simulation hand session/mode/freshness isolation\n";
}
