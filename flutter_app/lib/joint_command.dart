import 'package:flutter/material.dart';
import 'package:roslibdart/roslibdart.dart';
import 'dart:math';

double pi = 3.141592653;

double roundDouble(double value, int places) {
  num mod = pow(10.0, places);
  return ((value * mod).round().toDouble() / mod);
}

void reset() {
  jointStates = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
  eulerPos = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]; // z = 853.144
  for (var i = 0; i < 5; i++) {
    joint[i].setValue(0.0);
  }
}

List<double> jointlimitsLower = [
  roundDouble(-1.658 * 180 / pi, 2),
  roundDouble(-0.873 * 180 / pi, 2),
  roundDouble(-2.10 * 180 / pi, 2),
  roundDouble(-2.36 * 180 / pi, 2),
  roundDouble(-1.7 * 180 / pi, 2),
  roundDouble(-2.36 * 180 / pi, 2)
];
List<double> jointlimitsUpper = [
  roundDouble(1.658 * 180 / pi, 2),
  roundDouble(1.92 * 180 / pi, 2),
  roundDouble(2.10 * 180 / pi, 2),
  roundDouble(2.36 * 180 / pi, 2),
  roundDouble(1.7 * 180 / pi, 2),
  roundDouble(2.36 * 180 / pi, 2)
];

List<double> jointStates = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
List<double> eulerPos = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];

class JointData {
  final int id;
  final String name;

  late double value;
  late double lower;
  late double upper;

  JointData(this.id, this.name) {
    value = jointStates[id];
    lower = jointlimitsLower[id];
    upper = jointlimitsUpper[id];
  }

  void setValue(double val) {
    value = val;
    jointStates[id] = value;
  }
}

List joint = [
  JointData(0, "Base"),
  JointData(1, "Shoulder"),
  JointData(2, "Elbow"),
  JointData(3, "Wrist 1"),
  JointData(4, "Wrist 2"),
  JointData(5, "Wrist 3"),
];

class Control extends StatefulWidget {
  const Control({super.key});

  @override
  State<Control> createState() => _ControlState();
}

class _ControlState extends State<Control> {
  double increment = 1;

  late Ros ros;
  late Topic jointStatesPub;
  late Topic eulerPosPub;
  late Topic gripperStatePub;

  @override
  void initState() {
    // ros = Ros(url: 'ws://127.0.0.1:9090');
    ros = Ros(url: 'ws://192.168.1.51:9090');
    jointStatesPub = Topic(
        ros: ros,
        name: '/controller/joint_states',
        type: "std_msgs/Float32MultiArray",
        reconnectOnClose: true,
        queueLength: 10,
        queueSize: 10);
    eulerPosPub = Topic(
        ros: ros,
        name: '/controller/euler_pos',
        type: "std_msgs/Float32MultiArray",
        reconnectOnClose: true,
        queueLength: 10,
        queueSize: 10);
    gripperStatePub = Topic(
        ros: ros,
        name: '/controller/gripper_state',
        type: "std_msgs/Int32",
        reconnectOnClose: true,
        queueLength: 10,
        queueSize: 10);
    ros.connect();
    jointStatesPub.advertise();
    eulerPosPub.advertise();
    gripperStatePub.advertise();
    super.initState();
  }

  void publishJoints() async {
    Map<String, dynamic> json = {"data": jointStates};
    await jointStatesPub.publish(json);
  }

  void publishPose() async {
    Map<String, dynamic> json = {"data": eulerPos};
    await eulerPosPub.publish(json);
  }

  @override
  Widget build(BuildContext context) {
    final ButtonStyle buttonStyle = ElevatedButton.styleFrom(
      backgroundColor: const Color.fromARGB(141, 33, 149, 243),
    );

    return MaterialApp(
      home: Scaffold(
        appBar: AppBar(
          title: const Text("Move the robot"),
          backgroundColor: Colors.teal,
          leading: IconButton(
            icon: const Icon(Icons.keyboard_arrow_left),
            onPressed: () {
              Navigator.pop(context);
              ros.close();
            },
          ),
        ),
        body: Container(
          padding: const EdgeInsets.symmetric(horizontal: 20),
          child: Center(
              child: Column(
            children: [
              const SizedBox(height: 5),
              Center(
                child: Row(
                  mainAxisAlignment: MainAxisAlignment.spaceAround,
                  children: [
                    ElevatedButton(
                        onPressed: () {
                          setState(() {
                            increment = 0.01;
                          });
                        },
                        style: buttonStyle,
                        child: const Text("0.01")),
                    ElevatedButton(
                        onPressed: () {
                          setState(() {
                            increment = 0.1;
                          });
                        },
                        style: buttonStyle,
                        child: const Text("0.1")),
                    ElevatedButton(
                        onPressed: () {
                          setState(() {
                            increment = 1;
                          });
                        },
                        style: buttonStyle,
                        child: const Text("1")),
                    ElevatedButton(
                        onPressed: () {
                          setState(() {
                            increment = 10;
                          });
                        },
                        style: buttonStyle,
                        child: const Text("10")),
                    IconButton(
                        onPressed: () {
                          setState(() {
                            reset();
                            publishJoints();
                            publishPose();
                          });
                        },
                        style: buttonStyle,
                        icon: const Icon(Icons.restart_alt)),
                  ],
                ),
              ),
              Column(
                children: List.generate(joint.length, (index) {
                  return Row(
                    mainAxisAlignment: MainAxisAlignment.center,
                    children: [
                      Text(joint[index].name),
                      IconButton(
                          onPressed: () {
                            setState(() {
                              if (joint[index].value > joint[index].lower) {
                                joint[index]
                                    .setValue(joint[index].value - increment);
                              } else {
                                joint[index].setValue(joint[index].lower);
                              }
                            });
                            publishJoints();
                          },
                          iconSize: 50,
                          icon: const Icon(Icons.arrow_left)),
                      Expanded(
                        child: SizedBox(
                          height: 25,
                          child: LinearProgressIndicator(
                            value: ((joint[index].value - joint[index].lower) /
                                (joint[index].upper - joint[index].lower)),
                            // value: 0.5,
                            backgroundColor: Colors.cyan[100],
                            valueColor: const AlwaysStoppedAnimation<Color>(
                                Colors.blue),
                          ),
                        ),
                      ),
                      IconButton(
                          onPressed: () {
                            setState(() {
                              if (joint[index].value < joint[index].upper) {
                                joint[index]
                                    .setValue(joint[index].value + increment);
                              } else {
                                joint[index].setValue(joint[index].upper);
                              }
                            });
                            publishJoints();
                          },
                          iconSize: 50,
                          icon: const Icon(Icons.arrow_right)),
                      Text(roundDouble(joint[index].value, 2).toString()),
                    ],
                  );
                }),
              ),
              // const SizedBox(height: 5),
// Joysticks
              Expanded(
                flex: 8,
                child: Row(
                  mainAxisAlignment: MainAxisAlignment.spaceAround,
                  children: [
                    // Rotations
                    Container(
                      padding: const EdgeInsets.all(0.0),
                      child: Column(
                        children: [
                          Row(
                            mainAxisAlignment: MainAxisAlignment.center,
                            children: [
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[3] -= increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image: AssetImage('assets/moins.png')),
                                iconSize: 30,
                              ),
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[5] += increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image:
                                        AssetImage('assets/fleche_haut.png')),
                                iconSize: 30,
                              ),
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[3] += increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image: AssetImage('assets/plus.png')),
                                iconSize: 30,
                              ),
                            ],
                          ),
                          Row(
                            mainAxisAlignment: MainAxisAlignment.center,
                            children: [
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[4] -= increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image:
                                        AssetImage('assets/fleche_gauche.png')),
                                iconSize: 30,
                              ),
                              const SizedBox(
                                width: 50,
                                child: Text(
                                  "R",
                                  style: TextStyle(
                                      fontSize: 30,
                                      fontWeight: FontWeight.bold),
                                  textAlign: TextAlign.center,
                                ),
                              ),
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[4] += increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image:
                                        AssetImage('assets/fleche_droite.png')),
                                iconSize: 30,
                              ),
                            ],
                          ),
                          Row(
                            mainAxisAlignment: MainAxisAlignment.center,
                            children: [
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[5] -= increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image: AssetImage('assets/fleche_bas.png')),
                                iconSize: 30,
                              ),
                            ],
                          ),
                        ],
                      ),
                    ),
                    const SizedBox(width: 20),
                    // Translations
                    Container(
                      padding: const EdgeInsets.all(0.0),
                      child: Column(
                        children: [
                          Row(
                            mainAxisAlignment: MainAxisAlignment.center,
                            children: [
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[2] -= increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image: AssetImage('assets/moins.png')),
                                iconSize: 30,
                              ),
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[0] += increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image:
                                        AssetImage('assets/fleche_haut.png')),
                                iconSize: 30,
                              ),
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[2] += increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image: AssetImage('assets/plus.png')),
                                iconSize: 30,
                              ),
                            ],
                          ),
                          Row(
                            mainAxisAlignment: MainAxisAlignment.center,
                            children: [
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[1] -= increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image:
                                        AssetImage('assets/fleche_gauche.png')),
                                iconSize: 30,
                              ),
                              const SizedBox(
                                width: 50,
                                child: Text(
                                  "T",
                                  style: TextStyle(
                                      fontSize: 30,
                                      fontWeight: FontWeight.bold),
                                  textAlign: TextAlign.center,
                                ),
                              ),
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[1] += increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image:
                                        AssetImage('assets/fleche_droite.png')),
                                iconSize: 30,
                              ),
                            ],
                          ),
                          Row(
                            mainAxisAlignment: MainAxisAlignment.center,
                            children: [
                              IconButton(
                                onPressed: () {
                                  setState(() {
                                    eulerPos[0] -= increment;
                                  });
                                  publishPose();
                                },
                                icon: const Image(
                                    image: AssetImage('assets/fleche_bas.png')),
                                iconSize: 30,
                              ),
                            ],
                          ),
                        ],
                      ),
                    ),
                  ],
                ),
              ),
              const SizedBox(
                height: 10,
              ),
              Expanded(
                flex: 2,
                child: Row(
                  mainAxisAlignment: MainAxisAlignment.spaceAround,
                  children: [
                    ElevatedButton(
                        onPressed: () {
                          Map<String, int> json = {"data": 1};
                          gripperStatePub.publish(json);
                        },
                        child: const Text(
                          "OPEN",
                          textAlign: TextAlign.center,
                          style: TextStyle(
                              fontSize: 15, fontWeight: FontWeight.bold),
                        )),
                    ElevatedButton(
                        onPressed: () {
                          Map<String, int> json = {"data": 0};
                          gripperStatePub.publish(json);
                        },
                        child: const Text(
                          "CLOSE",
                          textAlign: TextAlign.center,
                          style: TextStyle(
                              fontSize: 15, fontWeight: FontWeight.bold),
                        )),
                  ],
                ),
              ),
            ],
          )),
        ),
      ),
    );
  }
}
