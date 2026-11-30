from rclpy.impl.rcutils_logger import RcutilsLogger
import numpy as np
import matplotlib.pyplot as plt
from multi_purpose_mpc_ros.core.MPC import MPC
from multi_purpose_mpc_ros.core.utils import format_time, m_per_sec_to_kmh

class SimulationLogger:
    def __init__(
            self,
            logger: RcutilsLogger,
            init_x: float,
            init_y: float,
            show_sim_animation: bool,
            show_plot_animation: bool,
            plot_results: bool,
            animation_interval: int):

        self._logger = logger
        self._show_sim_animation = show_sim_animation
        self._show_plot_animation = show_plot_animation
        self._plot_results = plot_results
        self._animation_interval = animation_interval
        self._pose_buffer_size = 5000

        self._stop_requested = False

        self.axes = None

        num_cols = 0
        if self._show_sim_animation:
            num_cols += 1
        if self._show_plot_animation:
            num_cols += 2

        if num_cols > 0:
            self.fig, self.axes = plt.subplots(1, num_cols, figsize=(5 * num_cols, 5))
            if num_cols == 1:
                self.axes = [self.axes]

        if self._show_sim_animation or self._show_plot_animation:
            self.fig.canvas.mpl_connect('key_press_event', self.on_key)

        # Logging containers
        self.init_x = init_x
        self.init_y = init_y
        self.x_log = np.full(self._pose_buffer_size, np.nan)
        self.y_log = np.full(self._pose_buffer_size, np.nan)
        self.x_log[0] = init_x
        self.y_log[0] = init_y
        self.pose_log_idx = 1

        self.v_log = [0.0]
        self.t_log = [0.0]
        self.delta_log = [0.0]

    def stop_requested(self):
        return self._stop_requested

    def on_key(self, event):
        if event.key == 'q':
            self._stop_requested = True

    def log(self, car, u, t):
        # Log car state
        self.x_log[self.pose_log_idx] = car.temporal_state.x
        self.y_log[self.pose_log_idx] = car.temporal_state.y
        self.pose_log_idx = (self.pose_log_idx + 1) % self._pose_buffer_size

        self.v_log.append(m_per_sec_to_kmh(u[0]))
        self.delta_log.append(np.degrees(u[1]))
        self.t_log.append(t)

    def plot_animation(self, t, loop, is_colliding: bool, u, mpc: MPC, car):
        idx = 0

        if loop % self._animation_interval == 0:
            if self._show_sim_animation:
                # Plot path and drivable area
                car.reference_path.show(self.axes[idx])

                # Plot car
                car.show(is_colliding, self.axes[idx])

                # Plot MPC prediction
                mpc.show_prediction(self.axes[idx])

                # Plot passed path
                self.axes[idx].plot(self.init_x, self.init_y, 'b*')
                x_log_ordered = np.concatenate((self.x_log[self.pose_log_idx:], self.x_log[:self.pose_log_idx]))
                y_log_ordered = np.concatenate((self.y_log[self.pose_log_idx:], self.y_log[:self.pose_log_idx]))
                self.axes[idx].plot(x_log_ordered, y_log_ordered)

                # Set figure title
                self.axes[idx].set_title(f'MPC Simulation: v(t): {m_per_sec_to_kmh(u[0]):.2f} km/s,\ndelta(t): {np.degrees(u[1]):.2f} deg, Duration: {format_time(t)}', fontsize=10)
                self.axes[idx].axis('off')
                idx += 1

            if self._show_plot_animation:
                self.axes[idx].cla()
                self.axes[idx].plot(self.t_log, self.v_log)
                self.axes[idx].set_xlabel('Time [s]')
                self.axes[idx].set_ylabel('Speed [km/h]')
                idx += 1

                self.axes[idx].cla()
                self.axes[idx].plot(self.t_log, self.delta_log)
                self.axes[idx].set_xlabel('Time [s]')
                self.axes[idx].set_ylabel('Steering Angle [deg]')
                idx += 1

            if idx > 0:
                plt.tight_layout()
                plt.pause(0.001)

    def show_results(self, car):
        if self._plot_results:
            if self.stop_requested or not self._show_sim_animation or not self._show_plot_animation:
                plt.close()
                self.fig, self.axes = plt.subplots(1, 3, figsize=(15, 5.5))
            for ax in self.axes:
                ax.cla()

            idx = 0
            car.reference_path.show(self.axes[idx])
            car.show(self.axes[idx])
            self.axes[idx].plot(self.x_log[0], self.y_log[0], 'b*')
            self.axes[idx].plot(self.x_log, self.y_log)
            self.axes[idx].set_title('Simulation result', fontsize=10)

            self.axes[idx].axis('off')
            idx += 1

            # plot results
            self.axes[idx].plot(self.t_log, self.v_log)
            self.axes[idx].set_xlabel('Time [s]')
            self.axes[idx].set_ylabel('Speed [km/h]')
            idx += 1

            self.axes[idx].plot(self.t_log, self.delta_log)
            self.axes[idx].set_xlabel('Time [s]')
            self.axes[idx].set_ylabel('Steering Angle [deg]')
            idx += 1

            plt.tight_layout()
            plt.show()
