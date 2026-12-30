def hiz_bul(ms):
    km = ms * 3.6
    knot = ms * 1.944
    return km, knot

def yon_bul(derece):
    if derece >= 315 or derece < 45:
        return "Kuzey"
    elif derece < 135:
        return "Doğu"
    elif derece < 225:
        return "Güney"
    else:
        return "Batı"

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

    while True:
        yon = input("Yön 0-359 arasında derece cinsinden: ")
        try:
            derece = float(yon)
            if derece < 0 or derece > 359:
                print("Hata: Yön 0 ile 359 arasında olmalı.")
                continue
            break
        except ValueError:
            print("Hata: Lütfen sayı gir.")

    km, knot = hiz_bul(ms)
    yon_adi = yon_bul(derece)
    ms = str(ms)
    km = str(km)
    knot = str(knot)
    print("Hızınız: "+ms+"m/s; "+km+"km/sa; "+knot+"knot")
    print("Yönünüz: "+yon_adi)
