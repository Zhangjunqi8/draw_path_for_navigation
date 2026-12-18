#include "draw_path/rviz/path_editor_panel.hpp"

#include <memory>
#include <string>

#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>

#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction.hpp"

namespace draw_path
{

PathEditorPanel::PathEditorPanel()
{
  auto * layout = new QVBoxLayout;

  auto * id_layout = new QHBoxLayout;
  id_layout->addWidget(new QLabel("Guide ID:"));
  guide_id_ = new QLineEdit("route_01");
  id_layout->addWidget(guide_id_);
  layout->addLayout(id_layout);

  guide_list_ = new QListWidget;
  guide_list_->setMaximumHeight(90);
  layout->addWidget(guide_list_);

  auto * first_buttons = new QHBoxLayout;
  save_button_ = new QPushButton("Save draft");
  load_button_ = new QPushButton("Load as draft");
  first_buttons->addWidget(save_button_);
  first_buttons->addWidget(load_button_);
  layout->addLayout(first_buttons);

  auto * second_buttons = new QHBoxLayout;
  activate_button_ = new QPushButton("Activate");
  clear_button_ = new QPushButton("Clear draft");
  refresh_button_ = new QPushButton("Refresh");
  second_buttons->addWidget(activate_button_);
  second_buttons->addWidget(clear_button_);
  second_buttons->addWidget(refresh_button_);
  layout->addLayout(second_buttons);

  status_ = new QLabel("Not initialized");
  status_->setWordWrap(true);
  layout->addWidget(status_);
  setLayout(layout);

  connect(save_button_, &QPushButton::clicked, this, [this] {
      save_draft();
    });
  connect(load_button_, &QPushButton::clicked, this, [this] {
      load_guide();
    });
  connect(activate_button_, &QPushButton::clicked, this, [this] {
      activate_guide();
    });
  connect(clear_button_, &QPushButton::clicked, this, [this] {
      clear_draft();
    });
  connect(refresh_button_, &QPushButton::clicked, this, [this] {
      refresh_guides();
    });
  connect(guide_list_, &QListWidget::itemClicked, this, [this](
      QListWidgetItem * item) {
      guide_id_->setText(item->text());
    });
}

void PathEditorPanel::onInitialize()
{
  const auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    set_status("ROS node is not available");
    return;
  }
  node_ = abstraction->get_raw_node();
  save_client_ = node_->create_client<srv::SaveGuide>(
    "/draw_path/save_guide");
  load_client_ = node_->create_client<srv::LoadGuide>(
    "/draw_path/load_guide");
  activate_client_ = node_->create_client<srv::ActivateGuide>(
    "/draw_path/activate_guide");
  list_client_ = node_->create_client<srv::ListGuides>(
    "/draw_path/list_guides");
  clear_client_ = node_->create_client<srv::ClearDraft>(
    "/draw_path/clear_draft");
  set_status("Select the mouse drawing tool, then drag on the map");
  refresh_guides();
}

void PathEditorPanel::save_draft()
{
  if (!save_client_ || !save_client_->service_is_ready()) {
    set_status("draw_path manager is not ready");
    return;
  }
  auto request = std::make_shared<srv::SaveGuide::Request>();
  request->id = guide_id_->text().toStdString();
  request->overwrite = true;
  QPointer<PathEditorPanel> self(this);
  (void)save_client_->async_send_request(
    request, [self](rclcpp::Client<srv::SaveGuide>::SharedFuture future) {
      const auto response = future.get();
      if (!self) {
        return;
      }
      QMetaObject::invokeMethod(
        self.data(), [self, response] {
          if (self) {
            self->set_status(response->message);
          }
        }, Qt::QueuedConnection);
    });
  set_status("Saving draft...");
}

void PathEditorPanel::load_guide()
{
  if (!load_client_ || !load_client_->service_is_ready()) {
    set_status("draw_path manager is not ready");
    return;
  }
  auto request = std::make_shared<srv::LoadGuide::Request>();
  request->id = guide_id_->text().toStdString();
  QPointer<PathEditorPanel> self(this);
  (void)load_client_->async_send_request(
    request, [self](rclcpp::Client<srv::LoadGuide>::SharedFuture future) {
      const auto response = future.get();
      if (!self) {
        return;
      }
      QMetaObject::invokeMethod(
        self.data(), [self, response] {
          if (self) {
            self->set_status(response->message);
          }
        }, Qt::QueuedConnection);
    });
  set_status("Loading guide...");
}

void PathEditorPanel::activate_guide()
{
  if (!activate_client_ || !activate_client_->service_is_ready()) {
    set_status("draw_path manager is not ready");
    return;
  }
  auto request = std::make_shared<srv::ActivateGuide::Request>();
  request->id = guide_id_->text().toStdString();
  QPointer<PathEditorPanel> self(this);
  (void)activate_client_->async_send_request(
    request, [self](
      rclcpp::Client<srv::ActivateGuide>::SharedFuture future) {
      const auto response = future.get();
      if (!self) {
        return;
      }
      QMetaObject::invokeMethod(
        self.data(), [self, response] {
          if (self) {
            self->set_status(response->message);
          }
        }, Qt::QueuedConnection);
    });
  set_status("Activating guide...");
}

void PathEditorPanel::clear_draft()
{
  if (!clear_client_ || !clear_client_->service_is_ready()) {
    set_status("draw_path manager is not ready");
    return;
  }
  auto request = std::make_shared<srv::ClearDraft::Request>();
  QPointer<PathEditorPanel> self(this);
  (void)clear_client_->async_send_request(
    request, [self](rclcpp::Client<srv::ClearDraft>::SharedFuture future) {
      const auto response = future.get();
      if (!self) {
        return;
      }
      QMetaObject::invokeMethod(
        self.data(), [self, response] {
          if (self) {
            self->set_status(response->message);
          }
        }, Qt::QueuedConnection);
    });
  set_status("Clearing draft...");
}

void PathEditorPanel::refresh_guides()
{
  if (!list_client_ || !list_client_->service_is_ready()) {
    return;
  }
  auto request = std::make_shared<srv::ListGuides::Request>();
  QPointer<PathEditorPanel> self(this);
  (void)list_client_->async_send_request(
    request, [self](rclcpp::Client<srv::ListGuides>::SharedFuture future) {
      const auto response = future.get();
      if (!self) {
        return;
      }
      QMetaObject::invokeMethod(
        self.data(), [self, response] {
          if (!self) {
            return;
          }
          self->guide_list_->clear();
          for (const auto & id : response->ids) {
            self->guide_list_->addItem(QString::fromStdString(id));
          }
        }, Qt::QueuedConnection);
    });
}

void PathEditorPanel::set_status(const std::string & message)
{
  status_->setText(QString::fromStdString(message));
}

}  // namespace draw_path

PLUGINLIB_EXPORT_CLASS(draw_path::PathEditorPanel, rviz_common::Panel)
