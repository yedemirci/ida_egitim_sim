while True:
    hiz = input("Hız (m/s, çıkmak için q): ")
    
    if hiz.lower() == 'q':
        print("Görüşürüz!")
        break
        
    try:
        ms = float(hiz)
        if ms < 0:
            print("Hata: Hız negatif olamaz.")
            continue
    except ValueError:
        print("Hata: Lütfen sayı gir.")
        continue
    yon = input("Lütfen 0-359 arasında derece cinsinden yön giriniz: ")
    try:
        derece = float(yon)
        if derece < 0:
            print("Hata: Yön negatif olamaz.")
            continue
    except ValueError:
        print("Hata: Lütfen sayı gir.")
        continue
        
    km = ms * 3.6
    knot = ms * 1.944
    
    km = str(km)
    knot = str(knot)
    ms = str(ms)
    yon = int(yon)
    
    print("Hızınız: "+ms+"m/s; "+km+"km/sa; "+knot+"knot")
    
    if yon >= 315 or yon < 45:
        print("Yönünüz: Kuzey")
    elif yon < 135:
        print("Yönünüz: Doğu")
    elif yon < 225:
        print("Yönünüz: Güney")
    else:
        print("Yönünüz: Batı")
    
