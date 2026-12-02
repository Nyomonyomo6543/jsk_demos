#!/usr/bin/env python3

from ultralytics import YOLO
import cv2
import io
import numpy as np
from PIL import Image as PILImage
from .config import RecogRobotConfig,RecogData,RealRobotConfig,DebugConfig

class pixel:
    width: int = 0
    height: int = 0

class Recognition:
    def __init__(self,show_log,status):
        self.status = status
        self.yolo_model = YOLO(RecogRobotConfig.recog_model_path)
        self.min_confidence = RecogRobotConfig.recog_min_confidence
        self.depth_min_distance =RecogRobotConfig.depth_min_distance
        self.depth_max_dinstace = RecogRobotConfig.depth_max_distance
        self.yolo_result = None
        self.camera_info_msg = None
        self.camera_image_msg = None
        self.camera_depth_msg = None
        self.can_get_distance = False
        self.nearest_gift = None
        self.nearest_bag = None
        self.bag_distance = 0
        self.gift_distance = 0
        self.pixel_average = 0
        self.last_see_direction = 0
        self.show_log = show_log
        if RealRobotConfig.debug_mode:
            cv2.namedWindow("YOLO Detection")
            cv2.createTrackbar("Gift Distance (cm)","YOLO Detection",200, 300,lambda x: None)
            cv2.createTrackbar("Bag Distance (cm)","YOLO Detection",200, 300,lambda x: None)

    def get_debug_distance(self, name):
        value = cv2.getTrackbarPos(f"{name} Distance (cm)","YOLO Detection")
        return value / 100.0
    
    #カメラの基本情報を取得し、確認する関数
    def check_image_depth_camera(self):
        self.can_get_distance = False
        self.show_log("カメラの基本情報を取得し、正しく起動可能そうか確認する関数を起動します")
        if self.camera_info_msg == None or self.camera_depth_msg == None:
            self.show_log("depth画像またはimage画像どちらかのmsgが送られてきていません","error")
            return False
        if self.camera_info_msg.width != self.camera_depth_msg.width or self.camera_info_msg.height !=self.camera_depth_msg.height:
            self.show_log("depth画像とimage画像のサイズが一致していません","error")
            return False
        self.show_log("depth画像とimage画像のサイズが一致することを確認しました")
        self.can_get_distance = True
        return True


    #画像認識して、どこにgiftオブジェクトがあるか
    def check_object_pos_in_pixel(self):
        self.show_log("画像認識して、どこにgiftオブジェクトがあるか確認する関数を起動します")
        max_conf_for_gift = -1.0
        max_conf_for_bag = -1.0
        if self.yolo_result is None:
            self.show_log("yoloからの認識情報がないため、bagの位置は見つかりませんでした")
            return None
        for box in self.yolo_result.boxes:
            #giftだったとき
            if int(box.cls[0].item()) == 0:
                conf = float(box.conf[0].item())
                if conf > max_conf_for_gift:
                    max_conf_for_gift = conf
                    self.nearest_gift = box
            # bagだったとき
            if int(box.cls[0].item()) == 1:
                conf = float(box.conf[0].item())
                if conf > max_conf_for_bag:
                    max_conf_for_bag = conf
                    self.nearest_bag = box

    #画像認識関連情報のcleanup
    def check_object_clean_up(self):
        self.nearest_gift = None
        self.nearest_bag = None
        self.gift_distance = 0.0
        self.bag_distance = 0.0
        self.pixel_average = 0.0

    # 画像のあるpixelにおける距離を求める
    def get_depth(self, x, y):
        if self.camera_depth_msg is None:
            self.show_log("depth画像が取得できていません")
            return None
        x = int(x)
        y = int(y)
        if not(0 <= x <self.camera_depth_msg.width and 0 <= y <self.camera_depth_msg.height):
            self.show_log("depth画像の参照範囲外です")
            return None
        if self.camera_depth_msg.encoding != "16UC1":
            self.show_log(f"未対応のencoding記法です {self.camera_depth_msg.encoding}","warn")
            return None
        #byte列をごちゃごちゃする(どの向きの列で来てるのか)
        dtype = np.dtype('>u2' if self.camera_depth_msg.is_bigendian else '<u2')
        # バイト列から指定ピクセルの深度値を取得
        offset = y * self.camera_depth_msg.step + x * 2
        depth_mm = np.frombuffer(self.camera_depth_msg.data,dtype=dtype,count=1,offset=offset)[0]
        if not self.depth_min_distance <= depth_mm <=self.depth_max_dinstace:
            self.show_log("指定された範囲外の距離結果がでました")
            return None
        #m単位に戻す
        return float (depth_mm) /1000.0

    #def 加重平均用
    def weighted_average(self,w,h,i,j):
        #マンハッタン距離で逆重み付けする
        return w/2+h/2 - abs(w/2-i)-abs(h/2-j)

    #画像の対象範囲ないのpixelの平均距離を取得する
    def get_average_distance(self,x,y,w,h):
        ave_distance,valid_count= 0.0 ,0.0
        if self.camera_depth_msg is None:
            self.show_log("depth画像が取得できていません")
            return None
        for i in range(int(w/2)):
            for j in range(int(h/2)):
                if self.get_depth(int(x + i - w/4), int(y + j - h/4)) is not None:
                    ave_distance +=self.get_depth(int(x + i - w/4), int(y + j - h/4)) * self.weighted_average(w,h,i,j) 
                    valid_count+=self.weighted_average(w,h,i,j)
                else:
                    continue
        if valid_count==0:
            self.show_log("有効なDepthデータが取得できませんでした","warn")
            return None
        ave_distance /= valid_count
        self.show_log(f"相対位置は{ave_distance}となりました")
        return ave_distance

    def format_distance(self, distance):
        if distance is None:
            return "取得失敗"
        return f"{distance:.2f}m"

    def draw_status(self, image, status, gift_distance, bag_distance):
        # 背景を暗くして文字を読みやすくする
        cv2.rectangle(image,(10, 10),(310, 125),(30, 30, 30),-1)
        # 描画内容
        texts = [
            f"STATUS: {status.name}",
            f"GIFT: {self.format_distance(gift_distance)}",
            f"BAG: {self.format_distance(bag_distance)}"
        ]
        for i, text in enumerate(texts):
            cv2.putText(image,text,(20, 40 + i * 35),cv2.FONT_HERSHEY_SIMPLEX,0.65,(0, 255, 0),2,cv2.LINE_AA)
        return image

    def recog_processor(self,camera_info_msg, camera_image_msg, camera_depth_msg,status):
        self.status = status
        self.camera_info_msg = camera_info_msg
        self.camera_image_msg = camera_image_msg
        self.camera_depth_msg = camera_depth_msg
        try:
            image = PILImage.open(io.BytesIO(bytes(self.camera_image_msg.data))).convert("RGB")
            results = self.yolo_model.predict(source=image,verbose =False,conf=0.6)
            #results = self.yolo_model.track(source=image,persist=True,conf=RecogRobotConfig.recog_min_confidence,tracker=RecogRobotConfig.tracker,verbose=False)
            self.yolo_result = results[0]
        except Exception as e:
            self.show_log(f"物体の位置推定に失敗しました: {e}","error")
            return None
        #カメラが使い物になるかを確認
        if not RealRobotConfig.debug_mode:
            if not self.check_image_depth_camera():
                return None
        #画像関連のcleanup
        image = results[0].plot()
        cv2.arrowedLine(image, (int(self.camera_info_msg.width/2),int(self.camera_info_msg.height/2)), (int(self.last_see_direction),int(self.camera_info_msg.height/2)), (0,0,255), thickness=3, line_type=cv2.LINE_8, shift=0, tipLength=0.1)
        self.check_object_clean_up()
        #オブジェクトの位置を確認
        self.check_object_pos_in_pixel()

        if self.nearest_gift != None:
            xb, yb, wb, hb = self.nearest_gift.xywh[0].tolist()
            self.pixel_average += xb
            if RealRobotConfig.debug_mode == True:
                self.gift_distance = self.get_debug_distance("Gift")
            else:
                self.gift_distance = self.get_average_distance(xb, yb, wb, hb)
        else:
            self.gift_distance = -1.0

        if self.nearest_bag != None:
            xb, yb, wb, hb = self.nearest_bag.xywh[0].tolist()
            self.pixel_average += xb
            if RealRobotConfig.debug_mode == True:
                self.bag_distance = self.get_debug_distance("Bag")
            else:
                self.bag_distance = self.get_average_distance(xb, yb, wb, hb)
        else:
            self.bag_distance = -1.0

        if self.gift_distance != -1.0 and self.bag_distance != -1.0:
            self.pixel_average /= 2.0
            self.last_see_direction = self.pixel_average

        elif self.gift_distance == -1.0 and self.bag_distance == -1.0:
            self.last_see_direction = self.last_see_direction
            self.pixel_average = -1.0
        else:
            self.last_see_direction = self.pixel_average
        
        result = RecogData(self.gift_distance, self.bag_distance, self.pixel_average, self.last_see_direction)        
        self.show_log(f"gift: {self.format_distance(self.gift_distance)}, bag: {self.format_distance(self.bag_distance)}, pixel: {self.format_distance(self.pixel_average)}","info")
        """
        if RealRobotConfig.debug_mode == True:
            if self.nearest_gift != None:
                self.gift_distance = self.get_debug_distance("Gift")
            else;
                self.gift_distance = -1.0
            if self.nearest_bag != None:
                self.bag_distance = self.get_debug_distance("Bag")
            else:
                self.bag_distance = -1.0
        else:
            if self.nearest_gift != None and self.nearest_bag != None:
                xb, yb, wb, hb = self.nearest_gift.xywh[0].tolist()
                xg, yg, wg, hg = self.nearest_bag.xywh[0].tolist()
                self.gift_distance = self.get_average_distance(xb, yb, wb, hb)
                self.bag_distance = self.get_average_distance(xg, yg, wg, hg)
                self.pixel_average = (xb + xg)/2
                self.last_see_direction = self.pixel_average
                self.show_log(f"gift: {self.format_distance(self.gift_distance)}, "f"bag: {self.format_distance(self.bag_distance)}","info")
            elif self.nearest_gift is None and self.nearest_bag != None:
                self.show_log("giftが見つかりません","warn")
                xg, yg, wg, hg = self.nearest_bag.xywh[0].tolist()
                self.bag_distance = self.get_average_distance(xg, yg, wg, hg)
                self.pixel_average = xg
                self.last_see_direction = self.pixel_average
                self.gift_distance = -1.0
                self.show_log(f"gift: -1,bag:{self.format_distance(self.bag_distance)}","info")
            elif self.nearest_gift != None and self.nearest_bag is None:
                self.show_log("bagが見つかりません","warn")
                xg, yg, wg, hg = self.nearest_gift.xywh[0].tolist()
                self.gift_distance = self.get_average_distance(xg, yg, wg, hg)
                self.pixel_average = xg
                self.last_see_direction = self.pixel_average
                self.bag_distance = -1.0
                self.show_log(f"gift: {self.format_distance(self.gift_distance)},bag:-1","info")
            else:
                self.show_log("2つのオブジェクトが同時に検出されていません","warn")
                self.bag_distance = -1.0
                self.gift_distance = -1.0
                self.pixel_average = -1.0
        result = RecogData(self.gift_distance, self.bag_distance, self.pixel_average, self.last_see_direction)
        """
        self.draw_status(image,self.status,result.gift_position,result.bag_position)
        cv2.imshow("YOLO Detection", image)
        cv2.waitKey(1)
        return result

            

        