# ROS 2 on the two Raspberry Pis

Both Pis run Ubuntu 24.04, so ROS 2 Jazzy comes from apt. Same steps on each.

    sudo apt install -y software-properties-common curl && sudo add-apt-repository -y universe
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list
    sudo apt update && sudo apt install -y ros-jazzy-ros-base python3-serial
    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && echo "export ROS_DOMAIN_ID=7" >> ~/.bashrc && source ~/.bashrc

`ros-base` is ROS 2 without the desktop tools, about a gigabyte. The domain id only has to be the
same on every machine that should see each other; 7 is arbitrary. `px4_msgs` is not needed for
the lock chain; it is needed only for `LINK=ros` on the drone Pi, built at the PX4 version flown.

## The chain: the drone's touchdown closes the carrier's bars

Carrier Pi, ESP32 on USB (`ls /dev/ttyUSB* /dev/ttyACM*` shows which; `sudo usermod -aG dialout $USER`
once, then log in again):

    python3 -m ugv.lock_node --port /dev/ttyUSB0 --auto

or the ESP32 on the hotspot (power bank, no cable), from any machine on it, the drone Pi included,
with the address the firmware prints at boot:

    python3 -m ugv.lock_node --udp 172.20.10.11:4210 --auto

Without the drone, the chain is exercised by publishing its phase by hand:

    ros2 topic pub --once /landing/phase std_msgs/msg/String "{data: touchdown}"

Drone Pi, the landing as usual plus its state on ROS 2:

    STATE=ros N=1; TRACK_S=20 ... python3 -m landing.run results/land/l$N.csv 0 - pid

Check from the carrier Pi before flying: `ros2 topic echo /landing/phase` must show the drone's
phase while its mission runs. By hand: `ros2 service call /carrier/lock/close std_srvs/srv/Trigger`,
and `ros2 topic echo /carrier/lock/state` shows the bars' position.

## If the two Pis do not see each other

DDS discovery uses multicast; a phone hotspot may block it. Give each Pi the other's address instead,
on both machines, with the addresses swapped:

    cat > ~/cyclonedds.xml <<'XML'
    <CycloneDDS><Domain><Discovery><Peers><Peer address="172.20.10.10"/></Peers></Discovery></Domain></CycloneDDS>
    XML
    echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/cyclonedds.xml" >> ~/.bashrc

with `sudo apt install ros-jazzy-rmw-cyclonedds-cpp` first. `ros2 topic list` on one Pi then shows
the other's topics.
