#include <cnoid/Plugin>
#include <cnoid/ItemManager>
#include <choreonoid_viewer/choreonoid_viewer.h>

namespace choreonoid_contact_candidate_generator_sample{
  void sample();
  class sampleItem : public choreonoid_viewer::ViewerBaseItem {
  public:
    static void initializeClass(cnoid::ExtensionManager* ext){ ext->itemManager().registerClass<sampleItem>("sampleItem"); }
  protected:
    virtual void main() override{ sample(); return;}
  };
  typedef cnoid::ref_ptr<sampleItem> sampleItemPtr;

  class ContactCandidateGeneratorSamplePlugin : public cnoid::Plugin
  {
  public:
    ContactCandidateGeneratorSamplePlugin() : Plugin("ContactCandidateGeneratorSample")
    {
      require("Body");
    }
    virtual bool initialize() override
    {
      sampleItem::initializeClass(this);
      return true;
    }
  };
}

CNOID_IMPLEMENT_PLUGIN_ENTRY(choreonoid_contact_candidate_generator_sample::ContactCandidateGeneratorSamplePlugin)
