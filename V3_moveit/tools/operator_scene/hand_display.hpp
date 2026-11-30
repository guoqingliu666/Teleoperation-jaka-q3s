#pragma once
#include <QJsonObject>
#include <QJsonArray>
#include <cmath>
#include <map>
#include <string>

namespace hand_display {
inline std::map<std::string,double> simulated(const QJsonObject& data,const QJsonObject& scene,double now) {
  const double session=data["session_started"].toDouble(-1);
  if(scene["mode"].toString()!="fake"||data["mode"].toString()!="fake"||data["source"].toString()!="simulation"||
     !data["active"].isBool()||!data["active"].toBool()||!std::isfinite(session)||session<=0||
     session!=scene["target_session_started"].toDouble(-1))return {};
  auto fresh=[&](const char* key,double ttl){double stamp=data[key].toDouble(-1);return data[key].isDouble()&&std::isfinite(stamp)&&now-stamp>=0&&now-stamp<ttl;};
  if(!fresh("updated",.15)||!fresh("input_received",.08))return {};
  const char* expected[]={"finger11","finger12","finger21","finger31","finger41","finger51","finger13","finger22","finger32","finger42","finger52"};
  auto names=data["joint_names"].toArray(),positions=data["position"].toArray();
  if(names.size()!=11||positions.size()!=11)return {};
  std::map<std::string,double> out;
  for(int i=0;i<11;i++){
    if(names[i].toString()!=expected[i]||!positions[i].isDouble()||!std::isfinite(positions[i].toDouble()))return {};
    out[std::string("DH_")+expected[i]]=positions[i].toDouble();
  }
  return out;
}
}
