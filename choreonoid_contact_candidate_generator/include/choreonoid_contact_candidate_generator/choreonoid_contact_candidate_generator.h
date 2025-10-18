#pragma once
#include <cnoid/Body>

namespace choreonoid_contact_candidate_generator{
  struct ContactCandidate {
    std::string name;
    std::string body_name;
    std::string link_name;
    cnoid::Vector3f p; // リンク座標系
    cnoid::Matrix3f R; // リンク座標系．zがリンク内側方向
  };
  void generateCC(const std::vector<cnoid::BodyPtr> bodies, std::vector<ContactCandidate>& ccs, double resolution=0.05);
  void generateCC(const cnoid::BodyPtr body, std::vector<ContactCandidate>& ccs, double resolution=0.05);
  void generateCC(const std::vector<cnoid::LinkPtr> links, std::vector<ContactCandidate>& ccs, double resolution=0.05);
  void generateCC(const cnoid::LinkPtr link, std::vector<ContactCandidate>& ccs, double resolution=0.05);
}
