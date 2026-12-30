"""Synthetic image publisher used only by verify.py."""
if __name__ == '__main__':
    import time
    import cv2
    import numpy as np
    import rclpy
    from sensor_msgs.msg import CompressedImage
    from verify import state

    rclpy.init()
    node = rclpy.create_node('test_image', namespace='/bori_sim')
    pub = node.create_publisher(CompressedImage, 'test_image', 1)
    image = np.zeros((240, 320, 3), np.uint8)
    cv2.circle(image, (140, 120), 22, (0, 220, 255), -1)
    msg = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', image)[1].tobytes())
    for _ in range(40):
        pub.publish(msg)
        time.sleep(.1)
        d = state()['data'] or {}
        if d.get('camera') and d.get('ball'):
            print('PASS: JPEG preview and yellow ball')
            break
    else:
        raise RuntimeError('Camera preview test failed')
    node.destroy_node()
    rclpy.shutdown()
