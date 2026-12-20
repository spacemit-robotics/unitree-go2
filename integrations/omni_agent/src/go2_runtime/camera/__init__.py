"""取图（contracts/body「取图」）：backend.py 是 runtime 和相机来源之间的接口，worker.py 把后端关在 runtime 的一个
线程里、管一次只取一张和时限，frames.py 写帧文件，fake.py 是测试用的假相机，snapshot.py 经 ROS 调快照节点。"""
