from math import isfinite

YONLER = ["Kuzey", "Kuzeydoğu", "Doğu", "Güneydoğu",
          "Güney", "Güneybatı", "Batı", "Kuzeybatı"]


def yorumla(hiz, derece):
    if not isfinite(hiz) or not isfinite(derece) or hiz < 0:
        raise ValueError("Hız negatif olamaz ve değerler sonlu olmalıdır.")
    if hiz == 0:
        durum = "Duruyor"
    elif hiz < 2:
        durum = "Yavaş"
    elif hiz < 5:
        durum = "Orta"
    else:
        durum = "Hızlı"

    # Her yön 45 derece kapsar. Kuzeyin merkezi 0 derecedir.
    aci = derece % 360
    yon = YONLER[int((aci + 22.5) // 45) % 8]
    return durum, yon


if __name__ == "__main__":
    try:
        hiz = float(input("Hız (m/s): ").replace(",", "."))
        derece = float(input("Pusula açısı (derece): ").replace(",", "."))
        durum, yon = yorumla(hiz, derece)
        print(f"{hiz:g} m/s | {durum} | {derece % 360:g}° | {yon}")
    except ValueError as hata:
        print("Geçersiz giriş. Sayıları kontrol et.", hata)
