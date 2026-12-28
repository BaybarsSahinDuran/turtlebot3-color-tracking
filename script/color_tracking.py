#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Kırmızı hedefi kamerayla bulur, hedefe yönelir ve lazer verisine göre
önünde 1 metre kala durur.
"""

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan

DURMA_MESAFESI = 1.0   # metre
ILERI_HIZ = 0.1        # m/s
ARAMA_DONUS_HIZI = 0.5 # rad/s
MAKS_DONUS_HIZI = 1.0  # rad/s
ON_ACI = 10            # robotun önünde, her iki yanda bakılan ışın sayısı


def kirmizi_maske(bgr_img):
    """Kırmızı, HSV renk çemberinin iki ucunda olduğu için iki aralık birleştirilir."""
    hsv_img = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2HSV)
    alt = cv2.inRange(hsv_img, np.array([0, 100, 100]), np.array([10, 255, 255]))
    ust = cv2.inRange(hsv_img, np.array([170, 100, 100]), np.array([180, 255, 255]))
    return cv2.bitwise_or(alt, ust)


def agirlik_merkezi(mask):
    """Maskenin ağırlık merkezini döndürür, hedef yoksa None döndürür."""
    M = cv2.moments(mask)
    if M['m00'] == 0:
        return None
    return int(M['m10'] / M['m00']), int(M['m01'] / M['m00'])


def on_mesafe(ranges, range_min):
    """Robotun önündeki en yakın mesafe. Geçersiz ölçümler (0, NaN) atlanır."""
    on = list(ranges[:ON_ACI]) + list(ranges[-ON_ACI:])
    gecerli = [r for r in on if r >= range_min]
    return min(gecerli) if gecerli else float('inf')


def hiz_hesapla(merkez, genislik, mesafe):
    """(doğrusal hız, açısal hız) döndürür."""
    engel_var = mesafe <= DURMA_MESAFESI

    if merkez is None:
        # Hedef görünmüyor: ara. Önde engel varsa ilerlemeden dön.
        return (0.0 if engel_var else ILERI_HIZ), ARAMA_DONUS_HIZI

    if engel_var:
        return 0.0, 0.0

    sapma = merkez[0] - genislik / 2
    donus = -float(sapma) / 100
    return ILERI_HIZ, max(-MAKS_DONUS_HIZI, min(MAKS_DONUS_HIZI, donus))


class RenkTakip():
    def __init__(self):
        rospy.init_node("renk_takip")
        self.bridge = CvBridge()
        self.min_on = None  # ilk lazer verisi gelene kadar robot hareket etmez
        self.pub = rospy.Publisher("cmd_vel", Twist, queue_size=10)
        rospy.on_shutdown(self.dur)
        rospy.Subscriber("scan", LaserScan, self.lazerCallback)
        rospy.Subscriber("camera/rgb/image_raw", Image, self.kameraCallback,
                         queue_size=1, buff_size=2**24)

    def dur(self):
        self.pub.publish(Twist())

    def lazerCallback(self, mesaj):
        self.min_on = on_mesafe(mesaj.ranges, mesaj.range_min)

    def kameraCallback(self, mesaj):
        if self.min_on is None:
            return

        img = self.bridge.imgmsg_to_cv2(mesaj, "bgr8")
        mask = kirmizi_maske(img)
        merkez = agirlik_merkezi(mask)

        hiz_mesaji = Twist()
        hiz_mesaji.linear.x, hiz_mesaji.angular.z = hiz_hesapla(
            merkez, img.shape[1], self.min_on)
        self.pub.publish(hiz_mesaji)

        if merkez is not None:
            cv2.circle(img, merkez, 5, (0, 255, 0), -1)
        cv2.imshow("Maske", mask)
        cv2.imshow("Robot Kamerasi", img)
        cv2.waitKey(1)


if __name__ == "__main__":
    try:
        RenkTakip()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        cv2.destroyAllWindows()
