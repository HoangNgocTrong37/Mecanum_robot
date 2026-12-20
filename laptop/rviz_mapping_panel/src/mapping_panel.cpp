#include <csignal>
#include <sys/types.h>

#include <QByteArray>
#include <QDateTime>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLineEdit>
#include <QLabel>
#include <QProcess>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <std_msgs/msg/string.hpp>

namespace mecanum_mapping
{
class Panel : public rviz_common::Panel
{
public:
  explicit Panel(QWidget * parent = nullptr) : rviz_common::Panel(parent)
  {
    setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 6, 8, 6);
    layout->setSpacing(6);
    devices_ = new QLabel(tr("Đang kiểm tra Jetson và thiết bị…"), this);
    devices_->setWordWrap(true);
    devices_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    layout->addWidget(devices_);
    auto edits = new QHBoxLayout();
    edits->setSpacing(6);
    undo_ = new QPushButton(tr("Xóa điểm cuối"), this);
    clear_ = new QPushButton(tr("Xóa tuyến"), this);
    edits->addWidget(undo_);
    edits->addWidget(clear_);
    layout->addLayout(edits);
    route_summary_ = new QLabel(tr("Chưa chọn đích."), this);
    route_summary_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    layout->addWidget(route_summary_);
    start_ = new QPushButton(tr("Tạo bản đồ mới"), this);
    drive_ = new QPushButton(tr("Bật tay cầm"), this);
    save_ = new QPushButton(tr("Lưu bản đồ"), this);
    finish_ = new QPushButton(tr("Kết thúc phiên quét"), this);
    run_ = new QPushButton(tr("Bắt đầu chạy tuyến"), this);
    halt_ = new QPushButton(tr("Dừng xe"), this);
    state_ = new QLabel(tr("Chưa mở phiên quét."), this);
    state_->setWordWrap(true);
    state_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Minimum);
    for (auto button : {start_, drive_, save_, finish_, run_, halt_}) {
      layout->addWidget(button);
    }
    layout->addWidget(state_);
    layout->addStretch(1);
    heartbeat_.setInterval(100);
    connect(&heartbeat_, &QTimer::timeout, this, [this]() {
      if (route_.state() == QProcess::Running) {
        route_.write("RUN\n");
      }
    });
    connect(run_, &QPushButton::clicked, this, [this]() {
      route_log_.clear();
      route_stopping_ = false;
      route_.start("python3",
        {qEnvironmentVariable("MECANUM_LAPTOP_DIR") + "/rviz_navigation.py"});
      heartbeat_.start();
      set_status(tr("Đang chạy tuyến đã chọn. Bấm Dừng xe để kết thúc."));
    });
    connect(halt_, &QPushButton::clicked, this, [this]() { stop_route(); stop_drive(); });
    connect(&route_, &QProcess::stateChanged, this, [this]() { update_buttons(); });
    connect(&route_, &QProcess::readyReadStandardOutput, this, [this]() {
      route_log_ = (route_log_ + route_.readAllStandardOutput()).right(4000);
      state_->setToolTip(QString::fromUtf8(route_log_));
      const auto line = QString::fromUtf8(route_log_).trimmed().section('\n', -1);
      if (line.startsWith(tr("Đang đi tới điểm")) || line.startsWith(tr("Đã tới điểm")) ||
        line.startsWith(tr("Chỉnh đích đa hướng")) || line.startsWith(tr("Đã vào đúng vị trí")) ||
        line.startsWith(tr("Tạm dừng")) || line.startsWith(tr("Nav2"))) {
        state_->setText(line);
      }
    });
    connect(&route_, &QProcess::readyReadStandardError, this, [this]() {
      route_log_ = (route_log_ + route_.readAllStandardError()).right(4000);
      state_->setToolTip(QString::fromUtf8(route_log_));
    });
    connect(&route_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
      if (error == QProcess::FailedToStart) {
        heartbeat_.stop();
        set_status(route_.errorString());
      }
    });
    connect(&route_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
      [this](int code, QProcess::ExitStatus status) {
        heartbeat_.stop();
        route_ready_ = false;
        update_buttons();
        ui_command({{"action", "clear"}});
        route_log_ += route_.readAllStandardOutput();
        if (route_stopping_) {
          set_status(tr("Đã dừng lượt chạy."));
        } else if (code == 0 && status == QProcess::NormalExit) {
          set_status(tr("Lượt chạy đã kết thúc. Chọn đích mới để tiếp tục."));
        } else {
          set_status(tr("Lượt chạy đã dừng. %1").arg(QString::fromUtf8(route_log_).trimmed()));
        }
        update_buttons();
      });
    connect(start_, &QPushButton::clicked, this, [this]() {
      const auto root = qEnvironmentVariable("MECANUM_LAPTOP_DIR");
      if (root.isEmpty()) {
        set_status(tr("Mở RViz qua laptop/view_map.sh."));
        return;
      }
      log_.clear();
      input_.clear();
      ready_ = saving_ = stopping_ = navigation_ = false;
      ui_command({{"action", "clear"}});
      route_ready_ = false;
      mapping_.start("python3", {root + "/mapping_session.py"});
      set_status(tr("Đang mở phiên SLAM mới. Chờ bản đồ đầu tiên."));
    });
    connect(drive_, &QPushButton::clicked, this, [this]() {
      if (gamepad_.state() != QProcess::NotRunning) {
        stop_drive();
        return;
      }
      drive_log_.clear();
      drive_input_.clear();
      gamepad_.start("python3",
        {qEnvironmentVariable("MECANUM_LAPTOP_DIR") + "/gamepad_drive.py", "--drive"});
      set_status(tr("Đang kết nối tay cầm và ESP32."));
    });
    connect(save_, &QPushButton::clicked, this, [this]() {
      // The driver must have exited before taking the map snapshot.
      if (gamepad_.state() == QProcess::NotRunning && mapping_.isWritable()) {
        bool ok = false;
        const auto name = QInputDialog::getText(this, tr("Lưu bản đồ"), tr("Tên bản đồ:"),
          QLineEdit::Normal, "ban_do_moi", &ok).trimmed();
        if (!ok || name.isEmpty()) { return; }
        saving_ = true;
        mapping_.write("SAVE " + name.toUtf8() + "\n");
        set_status(tr("Đang lưu bản đồ trên Jetson."));
      }
    });
    connect(finish_, &QPushButton::clicked, this, [this]() {
      stop_drive();
      stopping_ = true;
      mapping_.write("FINISH\n");
      mapping_.closeWriteChannel();
      set_status(tr("Đang kết thúc phiên SLAM."));
    });
    connect(&mapping_, &QProcess::readyReadStandardOutput, this, &Panel::read_status);
    connect(&mapping_, &QProcess::readyReadStandardError, this, [this]() {
      log_ = (log_ + mapping_.readAllStandardError()).right(3000);
    });
    connect(&mapping_, &QProcess::stateChanged, this, [this]() { update_buttons(); });
    connect(&gamepad_, &QProcess::stateChanged, this, [this]() { update_buttons(); });
    connect(&mapping_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
      if (error == QProcess::FailedToStart) {
        set_status(mapping_.errorString());
      }
    });
    connect(&gamepad_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
      if (error == QProcess::FailedToStart) {
        set_status(gamepad_.errorString());
      }
    });
    connect(&gamepad_, &QProcess::readyReadStandardOutput, this,
      [this]() {
        const auto data = gamepad_.readAllStandardOutput();
        drive_log_ = (drive_log_ + data).right(3000);
        drive_input_ += data;
        int end;
        while ((end = drive_input_.indexOf('\n')) >= 0) {
          const auto line = drive_input_.left(end).trimmed();
          drive_input_.remove(0, end + 1);
          if (line.startsWith("ESP32: bắt tay thành công.")) {
            set_status(tr("Đã kết nối. Thả L1 khi hai cần ở giữa, rồi giữ L1 để lái."));
          }
        }
      });
    connect(&gamepad_, &QProcess::readyReadStandardError, this, [this]() {
      drive_log_ = (drive_log_ + gamepad_.readAllStandardError()).right(3000);
      state_->setToolTip(QString::fromUtf8(drive_log_).trimmed());
    });
    connect(&gamepad_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
      [this](int code, QProcess::ExitStatus status) {
        if (!stopping_ && (code != 0 || status != QProcess::NormalExit)) {
          drive_log_ += gamepad_.readAllStandardOutput();
          drive_log_ += gamepad_.readAllStandardError();
          const auto detail = QString::fromUtf8(drive_log_).trimmed().section('\n', -1);
          set_status(tr("Điều khiển đã dừng. %1").arg(detail));
        }
        update_buttons();
      });
    connect(&mapping_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
      [this](int code, QProcess::ExitStatus status) {
        read_status();
        stop_drive();
        ready_ = saving_ = stopping_ = false;
        if (code == 0 && status == QProcess::NormalExit) {
          set_status(navigation_ ?
            tr("Nav2 đang khởi động. Chọn 2D Goal Pose khi bản đồ sẵn sàng.") :
            tr("Phiên quét đã kết thúc. Có thể tạo bản đồ mới."));
        } else if (!state_->text().startsWith(tr("Lỗi:"))) {
          set_status(tr("Lỗi: mất kết nối với phiên quét."));
        }
        state_->setToolTip(QString::fromUtf8(log_));
        update_buttons();
      });
    connect(undo_, &QPushButton::clicked, this, [this]() { ui_command({{"action", "undo"}}); });
    connect(clear_, &QPushButton::clicked, this, [this]() { ui_command({{"action", "clear"}}); });
    health_timer_.setInterval(5000);
    connect(&health_timer_, &QTimer::timeout, this, [this]() { check_health(); });
    connect(&health_, &QProcess::readyReadStandardOutput, this, [this]() {
      health_input_ += health_.readAllStandardOutput();
    });
    connect(&health_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
      [this](int, QProcess::ExitStatus) {
        const auto data = QJsonDocument::fromJson(health_input_.trimmed()).object();
        auto mark = [&data](const char * key) { return data[key].toBool() ? QString::fromUtf8("✓") : QString::fromUtf8("—"); };
        devices_->setText(tr("Jetson %1 | LiDAR %2 | ESP32 %3 | Tay cầm %4")
          .arg(mark("jetson"), mark("lidar"), mark("esp32"), mark("gamepad")));
      });
    health_timer_.start();
    update_buttons();
  }

  void onInitialize() override
  {
    auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    command_pub_ = node->create_publisher<std_msgs::msg::String>("/mecanum/ui_command", 10);
    status_sub_ = node->create_subscription<std_msgs::msg::String>("/mecanum/ui_status",
      rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr msg) {
        const auto text = QByteArray::fromStdString(msg->data);
        QMetaObject::invokeMethod(this, [this, text]() {
          const auto data = QJsonDocument::fromJson(text).object();
          route_ready_ = data["route_ready"].toBool();
          localized_ = data["localized"].toBool();
          connected_ = data["connected"].toBool();
          point_count_ = data["count"].toInt();
          route_summary_->setText(tr("%1 điểm | %2 | %3").arg(point_count_)
            .arg(route_ready_ ? tr("Đã có đường") : tr("Chưa có đường"))
            .arg(localized_ ? tr("Có định vị") : tr("Chưa định vị")));
          const auto message = data["message"].toString();
          if (!message.isEmpty() && message != last_remote_) {
            last_remote_ = message;
            if (route_.state() == QProcess::NotRunning && gamepad_.state() == QProcess::NotRunning && mapping_.state() == QProcess::NotRunning) {
              state_->setText(message);
            }
          }
          update_buttons();
        }, Qt::QueuedConnection);
      });
    const auto snapshot = qEnvironmentVariable("MECANUM_UI_SNAPSHOT");
    if (!snapshot.isEmpty()) {
      QTimer::singleShot(3000, this, [this, snapshot]() { grab().save(snapshot); });
    }
    check_health();
  }

  ~Panel() override
  {
    health_timer_.stop();
    if (health_.state() != QProcess::NotRunning) {
      health_.terminate();
      health_.waitForFinished(1500);
    }
    stop_route();
    if (!route_.waitForFinished(2500) && route_.state() != QProcess::NotRunning) {
      route_.terminate();
      route_.waitForFinished(1500);
    }
    stop_drive();
    mapping_.closeWriteChannel();
    if (!gamepad_.waitForFinished(1200) && gamepad_.state() != QProcess::NotRunning) {
      gamepad_.kill();
      gamepad_.waitForFinished(1000);
    }
    if (!mapping_.waitForFinished(6500) && mapping_.state() != QProcess::NotRunning) {
      mapping_.kill();
      mapping_.waitForFinished(1000);
    }
  }

private:
  void ui_command(const QJsonObject & object)
  {
    if (!command_pub_) { return; }
    std_msgs::msg::String msg;
    msg.data = QJsonDocument(object).toJson(QJsonDocument::Compact).toStdString();
    command_pub_->publish(msg);
  }

  void check_health()
  {
    if (health_.state() != QProcess::NotRunning) { return; }
    health_input_.clear();
    health_.start("python3", {qEnvironmentVariable("MECANUM_LAPTOP_DIR") + "/robot_status.py"});
  }

  void stop_route()
  {
    route_stopping_ = true;
    heartbeat_.stop();
    route_.closeWriteChannel();
    if (route_.state() != QProcess::NotRunning) {
      set_status(tr("Đang dừng xe."));
    }
  }

  void stop_drive()
  {
    if (gamepad_.processId() > 0) {
      ::kill(static_cast<pid_t>(gamepad_.processId()), SIGINT);
    } else if (gamepad_.state() != QProcess::NotRunning) {
      gamepad_.kill();
    }
  }

  void read_status()
  {
    input_ += mapping_.readAllStandardOutput();
    int end;
    while ((end = input_.indexOf('\n')) >= 0) {
      const auto line = input_.left(end).trimmed();
      input_.remove(0, end + 1);
      if (line.startsWith("READY ")) {
        ready_ = true;
        set_status(tr("Đã có bản đồ mới. Bật tay cầm để quét."));
      } else if (line.startsWith("STATUS ")) {
        set_status(QString::fromUtf8(line.mid(7)));
      } else if (line.startsWith("SAVED ")) {
        saving_ = false;
        set_status(tr("Đã lưu: %1").arg(QString::fromUtf8(line.mid(6))));
      } else if (line.startsWith("SAVE_ERROR ")) {
        saving_ = false;
        set_status(tr("Lỗi lưu: %1").arg(QString::fromUtf8(line.mid(11))));
      } else if (line.startsWith("NAVIGATION ")) {
        navigation_ = true;
      } else if (line.startsWith("ERROR ")) {
        set_status(tr("Lỗi: %1").arg(QString::fromUtf8(line.mid(6))));
      }
    }
  }

  void set_status(const QString & text)
  {
    state_->setText(text);
    update_buttons();
  }

  void update_buttons()
  {
    const bool active = mapping_.state() != QProcess::NotRunning;
    const bool driving = gamepad_.state() != QProcess::NotRunning;
    const bool running = route_.state() != QProcess::NotRunning;
    ui_command({{"busy", active || driving || running}});
    undo_->setEnabled(!active && !driving && !running && point_count_ > 0);
    clear_->setEnabled(!active && !driving && !running && point_count_ > 0);
    start_->setEnabled(!active && !driving && !running);
    drive_->setEnabled(!running && !saving_ && !stopping_ && (!active || ready_));
    drive_->setText(driving ? tr("Tắt tay cầm") : tr("Bật tay cầm"));
    save_->setEnabled(active && ready_ && !driving && !saving_ && !stopping_);
    finish_->setEnabled(active && !saving_ && !stopping_);
    run_->setEnabled(!active && !driving && !running && route_ready_ && connected_ && localized_);
    halt_->setEnabled(running || driving);
  }

  QProcess mapping_, gamepad_, route_, health_;
  QTimer health_timer_;
  QPushButton *undo_, *clear_;
  QLabel *devices_, *route_summary_;
  QByteArray health_input_;
  QString last_remote_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  bool route_ready_ = false, localized_ = false, connected_ = false;
  int point_count_ = 0;
  QTimer heartbeat_;
  QPushButton *start_, *drive_, *save_, *finish_, *run_, *halt_;
  QLabel *state_;
  QByteArray log_, input_, route_log_, drive_log_, drive_input_;
  bool route_stopping_ = false;
  bool ready_ = false, saving_ = false, stopping_ = false, navigation_ = false;
};
}  // namespace mecanum_mapping

PLUGINLIB_EXPORT_CLASS(mecanum_mapping::Panel, rviz_common::Panel)
