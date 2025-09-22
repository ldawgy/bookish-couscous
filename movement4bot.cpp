void cmdVelCallback(const void *msg_in) {
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msg_in;
    float Vx = msg->linear.x, Vy = msg->linear.y, omega = msg->angular.z;
    float V1 = Vx + omega * 0.15;
    float V2 = -0.5 * Vx + 0.866 * Vy + omega * 0.15;
    float V3 = -0.5 * Vx - 0.866 * Vy + omega * 0.15;

    command_velocity(V1, V2, V3);