#include <choreonoid_contact_candidate_generator/choreonoid_contact_candidate_generator.h>
#include <cnoid/MeshExtractor>
#include <cnoid/MeshFilter>
#include <cnoid/SceneGraph>
#include <cnoid/SceneDrawables>

namespace choreonoid_contact_candidate_generator{
  void generateCC(const std::vector<cnoid::BodyPtr> bodies, std::vector<ContactCandidate>& ccs, double resolution) {
    for (int i=0; i<bodies.size(); i++) generateCC(bodies[i], ccs, resolution);
  }
  void generateCC(const cnoid::BodyPtr body, std::vector<ContactCandidate>& ccs, double resolution) {
    for (int i=0; i<body->numLinks(); i++) generateCC(body->link(i), ccs, resolution);
  }
  void generateCC(const std::vector<cnoid::LinkPtr> links, std::vector<ContactCandidate>& ccs, double resolution) {
    for (int i=0; i<links.size(); i++) generateCC(links[i], ccs, resolution);
  }
  void generateCC(const cnoid::LinkPtr link, std::vector<ContactCandidate>& ccs, double resolution) {
    if (link->collisionShape()->numChildObjects()==0) return;
    cnoid::MeshExtractor meshExtractor;
    cnoid::MeshFilter meshFilter;
    cnoid::SgMeshPtr mesh = meshExtractor.integrate(link->collisionShape());
    if(!mesh || (mesh->numTriangles() == 0)) return;

    std::string linkName = link->name();
    std::string bodyName = link->body()->name();

    meshFilter.generateNormals(mesh,M_PI,true);
    std::vector<std::vector<std::vector<std::vector<ContactCandidate> > > > bin;
    mesh->updateBoundingBox();
    cnoid::BoundingBoxf bbx = mesh->boundingBox();
    cnoid::Vector3f bbxSize = bbx.max() - bbx.min();
    bin.resize(int(bbxSize[0]/resolution)+1);
    for(int x=0;x<bin.size();x++){
      bin[x].resize(int(bbxSize[1]/resolution)+1);
      for(int y=0;y<bin[x].size();y++){
        bin[x][y].resize(int(bbxSize[2]/resolution)+1);
      }
    }

    float normalAngle = M_PI/3;
    for(int i=0;i<mesh->numTriangles();i++){
      cnoid::Vector3f v0 = mesh->vertices()->at(mesh->triangle(i)[0]);
      cnoid::Vector3f v1 = mesh->vertices()->at(mesh->triangle(i)[1]);
      cnoid::Vector3f v2 = mesh->vertices()->at(mesh->triangle(i)[2]);
      cnoid::Vector3f normal = - mesh->normals()->at(mesh->normalIndices()[i*3]); // linkの内側に向かう方向

      float l1 = (v1 - v0).norm();
      float l2 = (v2 - v0).norm();
      cnoid::Vector3f d1 = (v1 - v0).normalized();
      cnoid::Vector3f d2 = (v2 - v0).normalized();

      for(float m=0;;){
        float n_max = (l1==0)? l2 : l2*(1-m/l1);
        for(float n=0;;){
          cnoid::Vector3f v = v0 + d1 * m + d2 * n;
          int x = int((v[0] - bbx.min()[0])/resolution);
          int y = int((v[1] - bbx.min()[1])/resolution);
          int z = int((v[2] - bbx.min()[2])/resolution);
          bool exists = false;
          for(int s=0;s<bin[x][y][z].size();s++){
            if(normalAngle >= std::acos(std::min(1.0f,(std::max(-1.0f,normal.dot(bin[x][y][z][s].R * cnoid::Vector3f::UnitZ())))))){
              exists = true;
              break;
            }
          }
          if(!exists){
            ContactCandidate cc;
	    cc.body_name = bodyName;
            cc.link_name = linkName;
            cc.p = v;
            cnoid::Vector3f z_axis = normal;
            cnoid::Vector3f x_axis = (z_axis==cnoid::Vector3f::UnitY() || z_axis==-cnoid::Vector3f::UnitY()) ? cnoid::Vector3f::UnitZ() : cnoid::Vector3f::UnitY().cross(z_axis);
            cnoid::Vector3f y_axis = z_axis.cross(x_axis);
            cc.R.col(0) = x_axis.normalized(); cc.R.col(1) = y_axis.normalized(); cc.R.col(2) = z_axis.normalized();
            bin[x][y][z].push_back(cc);
          }

          if(n>= n_max) break;
          else n = std::min(n+resolution, (double)n_max);
        }

        if(m>=l1) break;
        else m = std::min(m+resolution, (double)l1);
      }
    }

    int id = 0;
    for(int x=0;x<bin.size();x++){
      for(int y=0;y<bin[x].size();y++){
        for(int z=0;z<bin[x][y].size();z++){
          for(int s=0;s<bin[x][y][z].size();s++){
            bin[x][y][z][s].name = bin[x][y][z][s].body_name + "_" + bin[x][y][z][s].link_name + "_cc_" + std::to_string(id);
            ccs.push_back(bin[x][y][z][s]);
            id++;
          }
        }
      }
    }

  }

}
