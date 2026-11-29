#pragma once
#include "target_markers.hpp"
#include <OgreMatrix4.h>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <QRadialGradient>

// Project genuine base-frame targets with the render camera, then composite
// the handles into the delivered pixels. They cannot be occluded by the hand
// or dropped by RViz's offscreen render queues. No synthetic/retained target.
namespace target_overlay {
inline bool project(const geometry_msgs::msg::Point& p,const Ogre::Matrix4& clip,
                    const QImage& image,QPointF& pixel) {
  auto v=clip*Ogre::Vector4(p.x,p.y,p.z,1.);
  if(!std::isfinite(v.w)||v.w<=1e-6)return false;
  double x=v.x/v.w,y=v.y/v.w,z=v.z/v.w;
  if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)||z < -1.||z > 1.)return false;
  pixel=QPointF((x+1.)*.5*image.width(),(1.-y)*.5*image.height());return true;
}

inline bool paint(QImage& image,const visualization_msgs::msg::MarkerArray& markers,
                  const Ogre::Matrix4& clip,bool tf_valid) {
  if(!tf_valid||image.isNull())return false;
  const target_display::Marker* sphere=nullptr;
  for(const auto& m:markers.markers)
    if(m.action==m.ADD&&m.id==3&&m.type==m.SPHERE)sphere=&m;
  QPainter painter(&image);painter.setRenderHint(QPainter::Antialiasing);
  QFont font=painter.font();font.setPixelSize(14);font.setBold(true);painter.setFont(font);
  // 执行点独立投影：请求球拖到画面外时，仍应看见 TCP 附近的执行点。
  for(const auto& m:markers.markers)if(m.action==m.ADD&&m.id==8&&m.type==m.SPHERE) {
    QPointF execution;if(!project(m.pose.position,clip,image,execution))continue;
    painter.setPen(QPen(QColor("#17212f"),2));painter.setBrush(QColor("#63efec"));painter.drawEllipse(execution,5,5);
    QPainterPath text;text.addText(execution+QPointF(8,17),font,"EXEC");
    painter.strokePath(text,QPen(QColor(12,19,30),3));painter.fillPath(text,QColor("#63efec"));
  }
  QPointF center;
  if(!sphere||!project(sphere->pose.position,clip,image,center)||
     !QRectF(image.rect()).adjusted(-10,-10,10,10).contains(center))return false;
  for(const auto& m:markers.markers){
    if(m.action!=m.ADD||m.id<0||m.id>2||m.type!=m.ARROW||m.points.size()!=2)continue;
    QPointF tip;if(!project(m.points[1],clip,image,tip))continue;
    QColor color=QColor::fromRgbF(m.color.r,m.color.g,m.color.b,1.);
    painter.setPen(QPen(QColor(12,19,30,220),6,Qt::SolidLine,Qt::RoundCap));painter.drawLine(center,tip);
    painter.setPen(QPen(color,3,Qt::SolidLine,Qt::RoundCap));painter.drawLine(center,tip);
    QPointF d=tip-center;double length=std::hypot(d.x(),d.y());
    if(length>10){
      d/=length;QPointF normal(-d.y(),d.x());
      QPolygonF arrow;arrow<<tip<<tip-9*d+4*normal<<tip-9*d-4*normal;
      painter.setPen(Qt::NoPen);painter.setBrush(color);painter.drawPolygon(arrow);
    }
    QPainterPath label;label.addText(tip+QPointF(5,-5),font,QString("XYZ").mid(m.id,1));
    painter.strokePath(label,QPen(QColor(12,19,30),3));painter.fillPath(label,color);
  }
  QRadialGradient fill(center-QPointF(2,2),11);fill.setColorAt(0,QColor("#fff8ce"));fill.setColorAt(.4,QColor("#ffcc52"));fill.setColorAt(1,QColor("#d77f09"));
  painter.setPen(QPen(QColor("#17212f"),2));painter.setBrush(fill);painter.drawEllipse(center,8,8);
  QPainterPath label;label.addText(center+QPointF(12,-12),font,"TARGET");
  painter.strokePath(label,QPen(QColor(12,19,30),3));painter.fillPath(label,QColor("#ffdc7e"));

  return true;
}
}
