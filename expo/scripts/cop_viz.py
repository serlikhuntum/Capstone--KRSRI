#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Visualisasi CoP / tumpuan kaki hexapod untuk RViz (topik /cop/markers, sama seperti cop_node.py lama).
 
Sumber data : /foot_state  (Float32MultiArray[13], diterbitkan node `sensor` / `foot_force_node`)
              [0..5] F tiap kaki (newton, perkiraan)  | [6..11] kontak 1/0  | [12] status 0=normal 1=tare -1=sensor error
              urutan L1 L2 L3 R1 R2 R3
 
Aturan tampilan (sesuai soal):
  * kaki MENAPAK      -> bola HIJAU,  label "Lx tumpu"   + "F=xx.xx"  (F > 2.00 N)
  * kaki TERANGKAT    -> bola ORANYE, label "Lx angkat"  + "F=0.00 N"   (tepat 0)
  * panah KUNING tegak ke atas di tiap kaki menapak; tinggi panah = F * arrow_scale (param, default 0.012 m)
  * segi-banyak tumpu (biru) = cembung dari kaki yang MENAPAK saja, titik merah = CoP = sum(F*p)/sum(F)
  * data basi / sensor error / tare ditampilkan sebagai teks status di atas gambar.
 
Python 2.7 / 3 compatible (Jetson + ROS Melodic/Noetic).
Jalankan:  rosrun expo cop_viz.py   (menerbitkan TF statis map->base_link otomatis; Fixed Frame RViz = map)
"""
from __future__ import division, print_function
import math
import os
import rospy
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Point, PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_srvs.srv import Trigger, TriggerResponse
try:
    import tf2_ros
    from geometry_msgs.msg import TransformStamped
except ImportError:          # tf2_ros tidak ada -> jalankan static_transform_publisher manual
    tf2_ros = None
 
NAMES = ["L1", "L2", "L3", "R1", "R2", "R3"]
# posisi sensor tiap kaki di bodi (mm): +X depan, +Y kiri  (sama dengan pmrt_leg_x/y di inverse_header.h)
LEG_X = [128.17, 0.0, -128.17, 128.17, 0.0, -128.17]
LEG_Y = [74.0, 148.0, 74.0, -74.0, -148.0, -74.0]
# offset label (m) agar teks tidak menimpa bola: baris depan -> di atas, belakang -> di bawah, tengah -> di sisi luar
LABEL_DX = [0.050, 0.0, -0.050, 0.050, 0.0, -0.050]
LABEL_DY = [0.0, 0.095, 0.0, 0.0, -0.095, 0.0]
 
F_CONTACT_MIN = 2.0      # N, hanya untuk pengaman tampilan; keputusan kontak sebenarnya dari node sensor (flag kontak)
COP_MIN_F = 2.0          # N, total gaya minimum agar CoP digambar
 
 
def convex_hull(pts):
    pts = sorted(set(pts))
    if len(pts) <= 2:
        return pts
 
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo = []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    up = []
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]
 
 
class CopViz(object):
    def __init__(self):
        self.frame = rospy.get_param("~frame_id", "base_link")
        self.timeout = rospy.get_param("~timeout", 0.5)
        self.arrow_scale = rospy.get_param("~arrow_scale", 0.012)   # meter tinggi panah per 1 satuan F (F=5 -> 6 cm)
        self.F = [0.0] * 6
        self.contact = [False] * 6
        self.status = 1.0
        self.open_mask = 0
        self.on_ground = True
        self.t_last = None
        self.px = [x / 1000.0 for x in LEG_X]
        self.py = [y / 1000.0 for y in LEG_Y]
        # TF statis map -> frame_id, supaya RViz dengan Fixed Frame "map" langsung bisa menggambar.
        # Matikan dengan _publish_tf:=false bila sistemmu sudah punya TF ke frame ini.
        parent = rospy.get_param("~parent_frame", "map")
        if rospy.get_param("~publish_tf", True) and tf2_ros is not None and parent != self.frame:
            self.tfb = tf2_ros.StaticTransformBroadcaster()
            t = TransformStamped()
            t.header.stamp = rospy.Time.now()
            t.header.frame_id = parent
            t.child_frame_id = self.frame
            t.transform.rotation.w = 1.0
            self.tfb.sendTransform(t)
        self.pub = rospy.Publisher("/cop/markers", MarkerArray, queue_size=5)
        # Nilai CoP numerik (BARU):
        #   /cop/xy     Float32MultiArray [x_mm, y_mm, F_total_N, valid(1/0), n_menapak]   -> rostopic echo / rqt_plot
        #   /cop/point  PointStamped (meter, frame_id) -> bisa ditampilkan langsung di RViz (display "PointStamped")
        self.pub_xy = rospy.Publisher("/cop/xy", Float32MultiArray, queue_size=5)
        self.pub_pt = rospy.Publisher("/cop/point", PointStamped, queue_size=5)
        # ---- NOL CoP (acuan berdiri rata): offset kecil yang dikurangkan dari CoP mentah ----
        #   rosservice call /cop/zero        -> rata-ratakan CoP 2 detik saat 6 kaki menapak, simpan sebagai titik nol
        #   rosservice call /cop/zero_clear  -> hapus offset
        self.off_path = os.path.expanduser("~/.ros/cop_offset.txt")
        self.off = [0.0, 0.0]            # meter
        self.zero_t0 = None
        self.zero_acc = []
        try:
            with open(self.off_path) as f:
                v = f.read().split()
                self.off = [float(v[0]), float(v[1])]
            rospy.loginfo("cop_viz: offset nol CoP dimuat X=%+.1f mm Y=%+.1f mm", self.off[0] * 1000, self.off[1] * 1000)
        except Exception:
            pass
        rospy.Service("/cop/zero", Trigger, self.srv_zero)
        rospy.Service("/cop/zero_clear", Trigger, self.srv_clear)
        rospy.Subscriber("/foot_state", Float32MultiArray, self.cb, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.tick)

    def srv_zero(self, _):
        self.zero_t0 = rospy.Time.now().to_sec()
        self.zero_acc = []
        return TriggerResponse(True, "Mengukur 2 detik: pastikan 6 kaki menapak, robot diam di lantai datar.")

    def srv_clear(self, _):
        self.off = [0.0, 0.0]
        self.zero_t0 = None
        try:
            os.remove(self.off_path)
        except OSError:
            pass
        return TriggerResponse(True, "Offset nol CoP dihapus.")
 
    def cb(self, m):
        if len(m.data) < 13:
            return
        self.F = [0.0 if math.isnan(f) else float(f) for f in m.data[0:6]]
        self.contact = [m.data[6 + i] > 0.5 for i in range(6)]
        self.status = m.data[12]
        if len(m.data) >= 15:
            self.open_mask = int(m.data[13])
            self.on_ground = m.data[14] > 0.5
        self.t_last = rospy.Time.now().to_sec()
 
    # ---------- util marker ----------
    def mk(self, ns, mid, mtype, rgba, sx=0.0, sy=0.0, sz=0.0):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = rospy.Time.now()
        m.ns = ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m
 
    def delete(self, ns, mid):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns = ns
        m.id = mid
        m.action = Marker.DELETE
        return m
 
    @staticmethod
    def pt(x, y, z=0.0):
        p = Point()
        p.x, p.y, p.z = x, y, z
        return p
 
    def text(self, ns, mid, x, y, z, s, size, rgba=(1, 1, 1, 1)):
        m = self.mk(ns, mid, Marker.TEXT_VIEW_FACING, rgba, sz=size)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.text = s
        return m
 
    # ---------- gambar ----------
    def tick(self, _):
        now = rospy.Time.now().to_sec()
        stale = (self.t_last is None) or ((now - self.t_last) > self.timeout)
        status = None
        if stale:
            status = "NO DATA /foot_state"
        elif self.status < 0:
            status = "SENSOR ERROR (kanal gagal dibaca)"
        elif self.status > 0:
            status = "TARE... angkat robot, jangan sentuh kaki"
 
        F = [0.0] * 6 if (stale or self.status != 0) else self.F
        con = [False] * 6 if (stale or self.status != 0) else [self.contact[i] and F[i] > 0.0 for i in range(6)]
 
        arr = MarkerArray()
 
        # badan (heksagon) + panah depan
        r = 0.075
        body = [(r * math.sin(math.radians(60 * k)), r * math.cos(math.radians(60 * k))) for k in range(6)]
        fill = self.mk("body", 0, Marker.TRIANGLE_LIST, (0.35, 0.45, 0.85, 0.35), 1, 1, 1)
        for k in range(6):
            a, b = body[k], body[(k + 1) % 6]
            fill.points += [self.pt(0, 0, -0.001), self.pt(a[0], a[1], -0.001), self.pt(b[0], b[1], -0.001)]
        arr.markers.append(fill)
        edge = self.mk("body", 1, Marker.LINE_STRIP, (0.6, 0.7, 1.0, 0.9), 0.003)
        edge.points = [self.pt(b[0], b[1]) for b in body + [body[0]]]
        arr.markers.append(edge)
        arrow = self.mk("body", 2, Marker.ARROW, (0.9, 0.9, 0.95, 0.9), 0.006, 0.014, 0.014)
        arrow.points = [self.pt(0, 0, 0.002), self.pt(0.075, 0, 0.002)]
        arr.markers.append(arrow)
        arr.markers.append(self.text("body", 3, 0.105, 0.0, 0.0, "DEPAN", 0.014, (0.8, 0.85, 1, 1)))
 
        # lengan kaki + bola + label
        links = self.mk("leg", 0, Marker.LINE_LIST, (0.10, 0.60, 0.60, 0.9), 0.012)
        links_off = self.mk("leg", 1, Marker.LINE_LIST, (0.30, 0.30, 0.33, 0.8), 0.012)
        for i in range(6):
            tgt = links if con[i] else links_off
            # pangkal lengan: titik di tepi badan yang searah kaki
            ang = math.atan2(self.py[i], self.px[i])
            tgt.points += [self.pt(0.075 * math.cos(ang) * 0.9, 0.075 * math.sin(ang) * 0.9),
                           self.pt(self.px[i], self.py[i])]
        arr.markers += [links, links_off]
 
        for i in range(6):
            col = (0.10, 0.85, 0.50, 1.0) if con[i] else (1.0, 0.55, 0.0, 1.0)
            s = self.mk("foot", i, Marker.SPHERE, col, 0.028, 0.028, 0.028)
            s.pose.position.x, s.pose.position.y, s.pose.position.z = self.px[i], self.py[i], 0.004
            arr.markers.append(s)
            label = "%s %s\nF=%.2f N" % (NAMES[i], "tumpu" if con[i] else "angkat", F[i] if con[i] else 0.0)
            arr.markers.append(self.text("label", i, self.px[i] + LABEL_DX[i], self.py[i] + LABEL_DY[i], 0.004,
                                         label, 0.014))
 
        # panah gaya: tegak ke atas, tinggi = F * arrow_scale (m per newton), hanya kaki yang menapak
        for i in range(6):
            if con[i] and F[i] > 0.0:
                h = min(F[i] * self.arrow_scale, 0.25)
                a = self.mk("force", i, Marker.ARROW, (1.0, 0.85, 0.1, 0.95), 0.008, 0.018, 0.022)
                a.points = [self.pt(self.px[i], self.py[i], 0.016), self.pt(self.px[i], self.py[i], 0.016 + h)]
                arr.markers.append(a)
            else:
                arr.markers.append(self.delete("force", i))
 
        # segi-banyak tumpu: hanya kaki yang MENAPAK
        pts = [(self.px[i], self.py[i]) for i in range(6) if con[i]]
        hull = convex_hull(pts)
        if len(hull) >= 2:
            ring = self.mk("support", 0, Marker.LINE_STRIP, (0.30, 0.40, 1.0, 1.0), 0.006)
            ring.points = [self.pt(p[0], p[1], 0.001) for p in (hull + [hull[0]] if len(hull) >= 3 else hull)]
            arr.markers.append(ring)
        else:
            arr.markers.append(self.delete("support", 0))
        if len(hull) >= 3:
            poly = self.mk("support", 1, Marker.TRIANGLE_LIST, (0.20, 0.30, 0.85, 0.35), 1, 1, 1)
            for k in range(1, len(hull) - 1):
                for p in (hull[0], hull[k], hull[k + 1]):
                    poly.points.append(self.pt(p[0], p[1], -0.0005))
            arr.markers.append(poly)
        else:
            arr.markers.append(self.delete("support", 1))
 
        # CoP = sum(F p) / sum(F) dari kaki menapak
        sF = sum(F[i] for i in range(6) if con[i])
        n_con = sum(con)
        valid = sF >= COP_MIN_F
        cx = cy = 0.0
        if valid:
            cx = sum(F[i] * self.px[i] for i in range(6) if con[i]) / sF
            cy = sum(F[i] * self.py[i] for i in range(6) if con[i]) / sF
            # pengukuran titik nol (hanya saat diminta lewat /cop/zero)
            if self.zero_t0 is not None:
                tn = rospy.Time.now().to_sec()
                if n_con == 6:
                    self.zero_acc.append((cx, cy))
                else:
                    self.zero_acc = []                   # ada kaki lepas -> ulang
                if tn - self.zero_t0 > 8.0:
                    rospy.logwarn("cop_viz: /cop/zero dibatalkan (6 kaki tidak menapak stabil 2 detik).")
                    self.zero_t0 = None
                elif len(self.zero_acc) >= 30:           # ~1.5 s data pada 20 Hz
                    self.off = [sum(p[0] for p in self.zero_acc) / len(self.zero_acc),
                                sum(p[1] for p in self.zero_acc) / len(self.zero_acc)]
                    self.zero_t0 = None
                    try:
                        with open(self.off_path, "w") as f:
                            f.write("%.6f %.6f\n" % (self.off[0], self.off[1]))
                    except Exception as e:
                        rospy.logwarn("cop_viz: gagal simpan offset: %s", e)
                    rospy.loginfo("cop_viz: titik nol CoP disimpan X=%+.1f mm Y=%+.1f mm", self.off[0] * 1000, self.off[1] * 1000)
            cx -= self.off[0]
            cy -= self.off[1]
            c = self.mk("cop", 0, Marker.SPHERE, (0.95, 0.15, 0.15, 1.0), 0.026, 0.026, 0.026)
            c.pose.position.x, c.pose.position.y, c.pose.position.z = cx, cy, 0.008
            arr.markers.append(c)
        else:
            arr.markers.append(self.delete("cop", 0))

        # ---- PUBLISH nilai X,Y ke topic ROS ----
        msg = Float32MultiArray()
        msg.data = [cx * 1000.0, cy * 1000.0, sF, 1.0 if valid else 0.0, float(n_con)]
        self.pub_xy.publish(msg)
        if valid:
            ps = PointStamped()
            ps.header.frame_id = self.frame
            ps.header.stamp = rospy.Time.now()
            ps.point.x, ps.point.y, ps.point.z = cx, cy, 0.008
            self.pub_pt.publish(ps)

        # ---- PANEL NILAI: SATU blok teks (tidak saling menimpa), di belakang badan ----
        cs = set(i for i in range(6) if con[i])
        if cs == set([0, 2, 4]):
            pola = "TRIPOD A (L1 L3 R2)"
        elif cs == set([1, 3, 5]):
            pola = "TRIPOD B (L2 R1 R3)"
        elif len(cs) == 6:
            pola = "6 KAKI"
        elif len(cs) == 0:
            pola = "-"
        else:
            pola = "TIDAK BERSIH (%d kaki)" % len(cs)
        fv = [F[i] if con[i] else 0.0 for i in range(6)]
        if valid:
            head = "CoP X : %+6.1f mm\nCoP Y : %+6.1f mm" % (cx * 1000.0, cy * 1000.0)
            rgba = (1.0, 1.0, 1.0, 1.0)
        else:
            head = "CoP X :   --\nCoP Y :   --"
            rgba = (0.7, 0.7, 0.7, 1.0)
        readout = "%s\nF total : %.1f N\nPola : %s\nL1 %5.2f  R1 %5.2f\nL2 %5.2f  R2 %5.2f\nL3 %5.2f  R3 %5.2f" % (
            head, sF, pola, fv[0], fv[3], fv[1], fv[4], fv[2], fv[5])
        arr.markers.append(self.text("cop", 1, -0.40, 0.0, 0.0, readout, 0.016, rgba))
        arr.markers.append(self.delete("cop", 2))     # tabel lama (digabung ke blok di atas)

        # sensor mati / robot diangkat (info tambahan dari node sensor; pembaca lama tidak terpengaruh)
        dead = [NAMES[i] for i in range(6) if (self.open_mask >> i) & 1]
        if dead and not stale:
            arr.markers.append(self.text("status", 1, 0.0, 0.0, 0.06, "SENSOR MATI/PUTUS: " + " ".join(dead) + "  (cek kabel/FSR)", 0.014, (1.0, 0.3, 0.3, 1.0)))
        else:
            arr.markers.append(self.delete("status", 1))
        if (not stale) and self.status == 0 and (not self.on_ground):
            arr.markers.append(self.text("status", 2, 0.0, 0.0, 0.09, "ROBOT DIANGKAT: semua F = 0.00", 0.014, (0.6, 0.9, 1.0, 1.0)))
        else:
            arr.markers.append(self.delete("status", 2))

        # status
        if status:
            arr.markers.append(self.text("status", 0, 0.0, 0.0, 0.03, status, 0.016, (1.0, 0.4, 0.3, 1.0)))
        else:
            arr.markers.append(self.delete("status", 0))
 
        self.pub.publish(arr)
 
 
if __name__ == "__main__":
    rospy.init_node("cop_viz")
    CopViz()
    rospy.spin()
 