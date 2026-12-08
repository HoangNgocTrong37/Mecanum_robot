#include <csignal>
#include <sys/types.h>

#include <QByteArray>
#include <QLabel>
#include <QProcess>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/panel.hpp>

namespace mecanum_mapping
{
class Panel : public rviz_common::Panel
{
public:
  explicit Panel(QWidget * parent = nullptr) : rviz_common::Panel(parent)
  {
    auto layout = new QVBoxLayout(this);
    start_ = new QPushButton(tr("Tạo bản đồ mới"), this);
    drive_ = new QPushButton(tr("Bật tay cầm"), this);
    save_ = new QPushButton(tr("Lưu bản đồ"), this);
    finish_ = new QPushButton(tr("Kết thúc phiên quét"), this);
    run_ = new QPushButton(tr("Bắt đầu chạy tuyến"), this);
    halt_ = new QPushButton(tr("Dừng xe"), this);
    state_ = new QLabel(tr("Chưa mở phiên quét."), this);
    state_->setWordWrap(true);
    for (auto button : {start_, drive_, save_, finish_, run_, halt_}) {
      layout->addWidget(button);
    }
    layout->addWidget(state_);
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
    connect(halt_, &QPushButton::clicked, this, [this]() { stop_route(); });
    connect(&route_, &QProcess::stateChanged, this, [this]() { update_buttons(); });
    connect(&route_, &QProcess::readyReadStandardOutput, this, [this]() {
      route_log_ = (route_log_ + route_.readAllStandardOutput()).right(4000);
      state_->setToolTip(QString::fromUtf8(route_log_));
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
      mapping_.start("python3", {root + "/mapping_session.py"});
      set_status(tr("Đang mở phiên SLAM mới. Chờ bản đồ đầu tiên."));
    });
    connect(drive_, &QPushButton::clicked, this, [this]() {
      if (gamepad_.state() != QProcess::NotRunning) {
        stop_drive();
        return;
      }
      gamepad_.start("python3",
        {qEnvironmentVariable("MECANUM_LAPTOP_DIR") + "/gamepad_drive.py", "--drive"});
      set_status(tr("Nhả L1 một lần, sau đó giữ L1 để lái."));
    });
    connect(save_, &QPushButton::clicked, this, [this]() {
      // The driver must have exited before taking the map snapshot.
      if (gamepad_.state() == QProcess::NotRunning && mapping_.isWritable()) {
        saving_ = true;
        mapping_.write("SAVE\n");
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
      [this]() { gamepad_.readAllStandardOutput(); });
    connect(&gamepad_, &QProcess::readyReadStandardError, this, [this]() {
      state_->setToolTip(QString::fromUtf8(gamepad_.readAllStandardError()).trimmed());
    });
    connect(&gamepad_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
      [this](int code, QProcess::ExitStatus status) {
        if (ready_ && !stopping_ && (code != 0 || status != QProcess::NormalExit)) {
          set_status(tr("Tay cầm đã ngắt hoặc không kết nối được."));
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
    update_buttons();
  }

  ~Panel() override
  {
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
    start_->setEnabled(!active && !driving && !running);
    drive_->setEnabled(active && ready_ && !saving_ && !stopping_);
    drive_->setText(driving ? tr("Tắt tay cầm") : tr("Bật tay cầm"));
    save_->setEnabled(active && ready_ && !driving && !saving_ && !stopping_);
    finish_->setEnabled(active && !saving_ && !stopping_);
    run_->setEnabled(!active && !driving && !running);
    halt_->setEnabled(running);
  }

  QProcess mapping_, gamepad_, route_;
  QTimer heartbeat_;
  QPushButton *start_, *drive_, *save_, *finish_, *run_, *halt_;
  QLabel *state_;
  QByteArray log_, input_, route_log_;
  bool route_stopping_ = false;
  bool ready_ = false, saving_ = false, stopping_ = false, navigation_ = false;
};
}  // namespace mecanum_mapping

PLUGINLIB_EXPORT_CLASS(mecanum_mapping::Panel, rviz_common::Panel)
