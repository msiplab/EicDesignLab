#!/usr/bin/python3
# coding: UTF-8
"""
ライントレースシミュレータ

説明

　コースの切り替えについては以下のプロパティを編集してください。

    - COURSE_IMG # コース画像（images フォルダの画像は 1.25 mm/pixel）
    - COURSE_RES # シミュレーションの解像度（コース画像を縮小して表示）

　走行中のデータ（モータ制御信号，ロータリーエンコーダで計測した車輪の回転数など）は，
  走行ごとに CSV ファイル（lf_sim_日時.csv）に保存されます。
  保存しない場合は LOGGING を False にしてください。

  このプログラムの実行には、以下のモジュールが必要です。

	- pygame
	- transitions
	- numpy
	- scipy

　* Windows 11 の場合：
  
  Windows 11 で python.org からダウンロードした Python を使う場合は、以下のようにしてモジュールをインストールしてください。

    > py -m pip install pygame transitions numpy scipy

  プログラムを実行する際は、main_mils_line_follower.py が存在するディレクトリに移動して、以下のコマンドを実行して下さい。

    > py main_mils_line_follower.py  

  * Raspberry Pi OS の場合：

   Raspberry Pi OS なら、以下のようにしてモジュールをインストールしてください。

    $ sudo apt-get install python3-pygame python3-transitions python3-numpy python3-scipy 

   プログラムを実行する際は、main_mils_line_follower.py が存在するディレクトリに移動して、以下のコマンドを実行して下さい。
   
　　$ python3 main_mils_line_follower.py 

All rights reserved 2019-2025 (c) Shogo MURAMATSU
"""
from mils_line_follower_body import LFPhysicalModel
from mils_line_follower_log import LFDataLogger
from transitions import Machine
import pygame
import numpy as np
import sys
import os
import math

# コースデータ画像（このファイルの場所を基準にした相対パス）
IMAGES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'images')
#COURSE_IMG = os.path.join(IMAGES_DIR, 'lfcourse.png')
#COURSE_IMG = os.path.join(IMAGES_DIR, 'course2025.png') # 2025 年度のコース（1.6 m x 0.9 m）
COURSE_IMG = os.path.join(IMAGES_DIR, 'course2026.png') # 2026 年度のコース（2.4 m x 1.2 m）
COURSE_IMG_RES = 1.25 # コース画像の解像度 mm/pixel
COURSE_RES = 2.5 # シミュレーションの解像度 mm/pixel

# 走行データのログ保存
LOGGING = True

# 色の定義
BLUE   = (  0, 0, 255 )
GREEN  = (  0, 255, 0 )

# メイン関数
def main():
    """ メイン関数
        
        フォトリフレクタの配置や車体の重さなどを設定して、
        シミュレータを走らせています。

        車体の大きさについては、LFPhysicalModelクラスで定数として
        設定しています。より現実に近い物理モデルは各自で検討してください。

    """
    # pygame の初期化
    pygame.init()

    # コースデータの読み込み
    course = LFCourse(COURSE_IMG,res=COURSE_RES,imgres=COURSE_IMG_RES)

    # 車体のインスタンス生成
    lf = LFPhysicalModel(course)

    # MILSオブジェクトのインスタンス生成
    mils = LFModelInTheLoopSimulation(lf)

    # シミュレーションの実行
    mils.run()

class LFCourse:
    """ コースデータ 
    
        ライントレース用のコースデータを保持する。

        res [mm/pixel]     シミュレーションの解像度
        imgres [mm/pixel]  コース画像の解像度

        コース画像を解像度 res に縮小して保持する
        （1.25 mm/pixel の 1280 x 720 pixel の画像なら 640 x 360 pixel）。
        フォトリフレクタの模擬のために，各画素の明るさ（白で1，黒で0，
        グレーはその間の値）の配列 brightness[x, y] も保持する。

    """
    def __init__(self,filename,res=2.5,imgres=1.25):
        self._filename = filename
        self._res = res
        image = pygame.image.load(self._filename)
        width, height = image.get_size()
        self._width  = round(width*imgres/res)
        self._height = round(height*imgres/res)
        self._image = pygame.transform.scale(image,(self._width,self._height))
        # 明るさ = 輝度（ITU-R 601-2）/ 255
        rgb = pygame.surfarray.array3d(self._image).astype(float) # [x, y, RGB]
        self._brightness = np.floor((299*rgb[:,:,0]+587*rgb[:,:,1]+114*rgb[:,:,2])/1000)/255

    @property
    def width(self):
        return self._width

    @property
    def height(self):
        return self._height

    @property
    def resolution(self):
        return self._res

    @property
    def realwidth(self):
        return self._width*self._res

    @property
    def realheight(self):
        return self._height*self._res

    @property
    def image(self):
        return self._image

    @property
    def brightness(self):
        return self._brightness

class LFModelInTheLoopSimulation(object):
    """ ライントレースMILSクラス 
    
        シミュレーションの状態遷移を管理
    
    """

    # シミュレータ状態の定義
    STATES = ('sinit','slocate','srotate','swait','srun','squit')

    # シミュレータ遷移の定義
    #
    #               +-------------------------------+
    #               ↓                           　  ↑
    # (sinit) → (slocate) → (srotate) → (swait) → (srun)
    #               |           |          |        |
    #               +-----------+-----+----+--------+
    #                                 ↓
    #                              (squit) 
    #
    # sinit:   初期設定*
    # slocate: ライントレーサー位置設定
    # srotate: ライントレーサー角度設定
    # swait:   走行準備
    # srun:    走行
    # squit:   終了
    #
    TRANSITIONS = (
        {'trigger': 'initialized', 'source': 'sinit',   'dest': 'slocate' },
        {'trigger': 'located',     'source': 'slocate', 'dest': 'srotate', 'after': 'lflag_false' },        
        {'trigger': 'rotated',     'source': 'srotate', 'dest': 'swait',   'after': 'rflag_false' },
        {'trigger': 'start',       'source': 'swait',   'dest': 'srun',    'after': ['lflag_false', 'log_start'] },
        {'trigger': 'stop',        'source': 'srun',    'dest': 'slocate', 'after': ['log_stop', 'reset'] },                
        {'trigger': 'quit',        'source': 'slocate', 'dest': 'squit',   'after': 'close'  },
        {'trigger': 'quit',        'source': 'srotate', 'dest': 'squit',   'after': 'close'  },
        {'trigger': 'quit',        'source': 'swait',   'dest': 'squit',   'after': 'close'  },
        {'trigger': 'quit',        'source': 'srun',    'dest': 'squit',   'after': ['log_stop', 'close'] }
    )

    def __init__(self, linefollower, fps = 20):

        self._clock = pygame.time.Clock()
        self._fps = fps

        # スクリーン設定
        self._linefollower = linefollower
        self._course = self._linefollower.course
        self._width  = self._course.width
        self._height = self._course.height
        self._screen = pygame.display.set_mode((self._width,self._height))

        # 状態遷移機械(SFM)の設定
        self._sfm = Machine(\
            model=self, \
            states=self.STATES, \
            initial=self.STATES[0], \
            transitions=self.TRANSITIONS, \
            ignore_invalid_triggers=True
        )
        self._flag_drag = False
        self._flag_rot  = False

        # 走行データのログ保存
        self._logger = LFDataLogger()

    def run(self):

        pygame.display.set_caption('ライントレース・シミュレーター')
        font40 = pygame.font.Font(None, 40)
        font20 = pygame.font.Font(None, 20)        
        elapsedtime = 0 # 経過時間をリセット

        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.quit()

            # 背景描画
            self._screen.blit(self._course.image,[0, 0])

            # 位置設定
            mouseX, mouseY = pygame.mouse.get_pos()
            mBtn1, mBtn2, mBtn3 = pygame.mouse.get_pressed()
            #txt1 = '{},{}'.format(mouseX, mouseY)
            #txt2 = '{}:{}:{}'.format(mBtn1,mBtn2,mBtn3)

            key = pygame.key.get_pressed()
            if self.state == 'sinit': 
                #msg = 'Initializing　...'
                # 初期化設定
                self._linefollower.set_position_mm(60,60) # mm
                self.initialized()

            #msg = '' # font20.render('', True, BLUE) 
            if self.state == 'slocate': 
                msg = 'Please locate the car with mouse.'
                # マウスポインタが車体上かつ左クリックならば
                # 車体をドラッグ
                rect = self._linefollower.get_rect_px()
                isMouseIn = rect[0] < mouseX and mouseX < rect[0]+rect[2] and \
                    rect[1] < mouseY and mouseY < rect[1]+rect[3]
                if (self._flag_drag or isMouseIn) and mBtn1 == 1:
                    if not self._flag_drag:
                        preX, preY = mouseX, mouseY
                        self._flag_drag = True
                    dx_px, dy_px = mouseX - preX, mouseY - preY
                    self._linefollower.move_px(dx_px,dy_px)                    
                    preX, preY = mouseX, mouseY
                elif self._flag_drag: # 設定終了判定
                    self.located()

            if self.state == 'srotate': 
                msg = 'Please rotate the car with mouse.'                
                # 左クリックならば車体を回転
                if mBtn1 == 1:
                    if not self._flag_rot:
                        center_px = self._linefollower.get_center_px()
                        self._flag_rot = True
                    dx_px = mouseX - center_px[0]
                    dy_px = mouseY - center_px[1]
                    angle = math.atan2(dy_px,dx_px)
                    self._linefollower.rotate(angle)
                elif self._flag_rot and mBtn1 == 0: # 設定終了判定
                    self.rotated()

            if self.state == 'swait':
                msg = 'Please click to run the car.'                                
                elapsedtime = 0 # 経過時間をリセット
                if mBtn1 == 1:
                    if not self._flag_drag:
                        self._flag_drag = True
                elif self._flag_drag:
                    self._flag_drag = False
                    self.start()

            if self.state == 'srun':
                msg = 'Please click to stop the car.'                                                
                if mBtn1 == 1:
                    self.stop()
                else:
                    self._linefollower.drive(self._fps)
                    elapsedtime += 1/self._fps # 経過時間を更新
                    if LOGGING:
                        self._logger.write(elapsedtime, self._linefollower)
                    # ロータリーエンコーダの計測値を表示
                    rpm_l, rpm_r = self._linefollower.read_encoders_rpm()
                    msg = 'Please click to stop the car.  L: {:.0f} rpm  R: {:.0f} rpm'.format(rpm_l, rpm_r)

            # キーボード入力
            if key[pygame.K_ESCAPE] == 1: # [ESC] ストップ
                self.stop()
            if key[pygame.K_SPACE] == 1: # [SPACE] スタート
                self.start()                                                                
            if key[pygame.K_q] == 1: # [q] 終了
                self.quit()                                                                                                

            # 画面描画
            self._linefollower.draw_body(self._screen)
            sur = font20.render(msg, True, BLUE)            
            self._screen.blit(sur,[10,self._height-20])
            smin = int(elapsedtime/60)%60
            ssec = int(elapsedtime)%60
            smsc = int(100*elapsedtime)%100
            stime = '{:02d}\'{:02d}\"{:02d}'.format(smin,ssec,smsc)
            surtime = font40.render(stime, True, GREEN)          
            self._screen.blit(surtime,[self._width-120,self._height-30])
            pygame.display.update()

            # クロック
            self._clock.tick(self._fps)

    def lflag_false(self):
        self._flag_drag = False

    def rflag_false(self):
        self._flag_rot = False    

    def reset(self):
        self._linefollower.reset()

    def log_start(self):
        if LOGGING:
            self._logger.start()

    def log_stop(self):
        self._logger.stop()

    def close(self):
        pygame.quit()
        sys.exit()

if __name__ == '__main__':
    main()
