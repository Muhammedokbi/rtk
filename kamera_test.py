import cv2
import numpy as np

def main():
    index_sol = 1
    index_sag = 3
    
    print(f"Kameralar açılıyor: Sol (Index {index_sol}), Sağ (Index {index_sag})...")
    
    cap_sol = cv2.VideoCapture(index_sol)
    cap_sag = cv2.VideoCapture(index_sag)
    
    if not cap_sol.isOpened():
        print(f"Hata: Sol kamera (Index {index_sol}) açılamadı.")
    if not cap_sag.isOpened():
        print(f"Hata: Sağ kamera (Index {index_sag}) açılamadı.")
        
    if not cap_sol.isOpened() and not cap_sag.isOpened():
        print("İki kamera da açılamadı. Çıkılıyor.")
        return

    print("Görüntü aktarımı başladı. Çıkmak için 'q' tuşuna basın.")

    while True:
        frames = []
        
        # Sol kamera okuma
        if cap_sol.isOpened():
            ret1, frame1 = cap_sol.read()
            if ret1:
                frame1 = cv2.resize(frame1, (640, 480))
                frames.append(frame1)
            else:
                frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
        else:
            frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
            
        # Sağ kamera okuma
        if cap_sag.isOpened():
            ret2, frame2 = cap_sag.read()
            if ret2:
                frame2 = cv2.resize(frame2, (640, 480))
                frames.append(frame2)
            else:
                frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
        else:
            frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
                
        # İki görüntüyü yan yana birleştir
        combined_frame = cv2.hconcat(frames)
        
        # Pencereye isim ver ve göster
        cv2.imshow('Kameralar: Sol (2) ve Sag (3)', combined_frame)
            
        # 'q' tuşuna basılırsa döngüden çık
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    # Her şeyi serbest bırak
    if cap_sol.isOpened(): cap_sol.release()
    if cap_sag.isOpened(): cap_sag.release()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
