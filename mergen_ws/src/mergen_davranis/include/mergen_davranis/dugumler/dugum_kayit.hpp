#pragma once

#include <behaviortree_cpp/bt_factory.h>

namespace mergen_davranis {

// Tum mergen_davranis kosul ve eylem dugumlerini BehaviorTreeFactory'ye kaydeder.
// Hem ROS dugumu hem de ROS'suz birim testleri bu ortak kayit fonksiyonunu kullanir.
void dugumleriKaydet(BT::BehaviorTreeFactory& fabrika);

}  // namespace mergen_davranis
