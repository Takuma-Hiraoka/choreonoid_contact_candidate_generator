#include <choreonoid_viewer/choreonoid_viewer.h>
#include <cnoid/Body>
#include <cnoid/BodyLoader>
#include <cnoid/MeshGenerator>
#include <ros/package.h>
#include <choreonoid_contact_candidate_generator/choreonoid_contact_candidate_generator.h>
#include <iostream>

namespace choreonoid_contact_candidate_generator_sample{
  void sample(){
    std::cerr << "sample" << std::endl;
    std::shared_ptr<choreonoid_viewer::Viewer> viewer = std::make_shared<choreonoid_viewer::Viewer>();
    std::vector<cnoid::BodyPtr> bodies;
    cnoid::BodyLoader bodyLoader;
    cnoid::BodyPtr robot = bodyLoader.load(ros::package::getPath("jvrc_models") + "/JAXON_JVRC/JAXON_JVRCmain.wrl");
    // reset manip pose
    robot->rootLink()->p() = cnoid::Vector3(0,0,1.0);
    robot->rootLink()->v().setZero();
    robot->rootLink()->R() = cnoid::Matrix3::Identity();
    robot->rootLink()->w().setZero();
    std::vector<double> reset_manip_pose{
      0.0, 0.0, -0.349066, 0.698132, -0.349066, 0.0,// rleg
        0.0, 0.0, -0.349066, 0.698132, -0.349066, 0.0,// lleg
        0.0, 0.0, 0.0, // torso
        0.0, 0.0, // head
        0.0, 0.959931, -0.349066, -0.261799, -1.74533, -0.436332, 0.0, -0.785398,// rarm
        0.0, 0.959931, 0.349066, 0.261799, -1.74533, 0.436332, 0.0, -0.785398,// larm
      -1.39, 1.39, -1.39, 1.39};
    for(int j=0; j < robot->numJoints(); ++j){
      robot->joint(j)->q() = reset_manip_pose[j];
    }
    robot->calcForwardKinematics();
    robot->calcCenterOfMass();
    bodies.push_back(robot);


    cnoid::MeshGenerator meshGenerator;
    cnoid::BodyPtr obstacle = new cnoid::Body();
    {
      cnoid::LinkPtr rootLink = new cnoid::Link();
      rootLink->setName("world");
      {
        {
          cnoid::SgShapePtr shape = new cnoid::SgShape();
          shape->setMesh(meshGenerator.generateBox(cnoid::Vector3(4,2,0.1)));
          cnoid::SgMaterialPtr material = new cnoid::SgMaterial();
          material->setTransparency(0);
          material->setDiffuseColor(cnoid::Vector3f(0.6, 0.6, 0.6));
          shape->setMaterial(material);
          cnoid::SgPosTransformPtr posTransform = new cnoid::SgPosTransform();
          posTransform->translation() = cnoid::Vector3(0,0,-0.05);
          posTransform->addChild(shape);
          rootLink->addShapeNode(posTransform);
        }
        {
          cnoid::SgShapePtr shape = new cnoid::SgShape();
          shape->setMesh(meshGenerator.generateBox(cnoid::Vector3(1,1,0.1)));
          cnoid::SgMaterialPtr material = new cnoid::SgMaterial();
          material->setTransparency(0);
          material->setDiffuseColor(cnoid::Vector3f(0.6, 0.6, 0.6));
          shape->setMaterial(material);
          cnoid::SgPosTransformPtr posTransform = new cnoid::SgPosTransform();
          posTransform->translation() = cnoid::Vector3(1.5,0,0.2+0.05);
          posTransform->addChild(shape);
          rootLink->addShapeNode(posTransform);
        }
      }
      obstacle->setRootLink(rootLink);
    }
    bodies.push_back(obstacle);

    for(int i=0; i<bodies.size(); i++) viewer->objects(bodies[i]);
    std::vector<choreonoid_contact_candidate_generator::ContactCandidate> ccs;
    choreonoid_contact_candidate_generator::generateCC(bodies, ccs, 0.1);

    std::vector<cnoid::SgNodePtr> drawOnObjects;
    for(int i=0;i<ccs.size();i++) {
      cnoid::SgLineSetPtr lines = new cnoid::SgLineSet;
      lines->setLineWidth(5.0);
      lines->getOrCreateColors()->resize(3);
      lines->getOrCreateColors()->at(0) = cnoid::Vector3f(1.0,0.0,0.0);
      lines->getOrCreateColors()->at(1) = cnoid::Vector3f(0.0,1.0,0.0);
      lines->getOrCreateColors()->at(2) = cnoid::Vector3f(0.0,0.0,1.0);
      lines->getOrCreateVertices()->resize(4);
      lines->colorIndices().resize(0);
      lines->addLine(0,1); lines->colorIndices().push_back(0); lines->colorIndices().push_back(0);
      lines->addLine(0,2); lines->colorIndices().push_back(1); lines->colorIndices().push_back(1);
      lines->addLine(0,3); lines->colorIndices().push_back(2); lines->colorIndices().push_back(2);
      cnoid::Isometry3 pose;
      for (int j=0; j<bodies.size(); j++) {
	if(bodies[j]->joint(ccs[i].link_name)) {
      pose.translation() = bodies[j]->joint(ccs[i].link_name)->p() + bodies[j]->joint(ccs[i].link_name)->R() * ccs[i].p.cast<double>();
	  pose.linear() = bodies[j]->joint(ccs[i].link_name)->R() * ccs[i].R.cast<double>();
	}
      }
      lines->getOrCreateVertices()->at(0) = pose.translation().cast<cnoid::Vector3f::Scalar>();
      lines->getOrCreateVertices()->at(1) = (pose * (0.05 * cnoid::Vector3::UnitX())).cast<cnoid::Vector3f::Scalar>();
      lines->getOrCreateVertices()->at(2) = (pose * (0.05 * cnoid::Vector3::UnitY())).cast<cnoid::Vector3f::Scalar>();
      lines->getOrCreateVertices()->at(3) = (pose * (0.05 * cnoid::Vector3::UnitZ())).cast<cnoid::Vector3f::Scalar>();
      drawOnObjects.push_back(lines);
    }
    viewer->drawOn(drawOnObjects);

    viewer->drawObjects();

  }
}
