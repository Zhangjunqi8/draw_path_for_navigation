#ifndef DRAW_PATH__RVIZ__PATH_EDITOR_PANEL_HPP_
#define DRAW_PATH__RVIZ__PATH_EDITOR_PANEL_HPP_

#include <memory>
#include <string>

#include "draw_path/srv/activate_guide.hpp"
#include "draw_path/srv/clear_draft.hpp"
#include "draw_path/srv/list_guides.hpp"
#include "draw_path/srv/load_guide.hpp"
#include "draw_path/srv/save_guide.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"

class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;

namespace draw_path
{

class PathEditorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  PathEditorPanel();

  void onInitialize() override;

private:
  void save_draft();
  void load_guide();
  void activate_guide();
  void clear_draft();
  void refresh_guides();
  void set_status(const std::string & message);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<srv::SaveGuide>::SharedPtr save_client_;
  rclcpp::Client<srv::LoadGuide>::SharedPtr load_client_;
  rclcpp::Client<srv::ActivateGuide>::SharedPtr activate_client_;
  rclcpp::Client<srv::ListGuides>::SharedPtr list_client_;
  rclcpp::Client<srv::ClearDraft>::SharedPtr clear_client_;

  QLineEdit * guide_id_;
  QListWidget * guide_list_;
  QPushButton * save_button_;
  QPushButton * load_button_;
  QPushButton * activate_button_;
  QPushButton * clear_button_;
  QPushButton * refresh_button_;
  QLabel * status_;
};

}  // namespace draw_path

#endif  // DRAW_PATH__RVIZ__PATH_EDITOR_PANEL_HPP_
