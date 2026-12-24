while(True):
    hız=input("Aracın hızı nedir? (m/s):")
    try:
        hız=float(hız)
        print(hız)
    except ValueError:
        if hız=="q":
            break
        else:
            print("ERROR:",hız, "LÜTFEN BİR SAYI GİRİNİZ")
            continue
    else:
        if hız<0:
            print("HATALI VERİ GİRDİNİZ")
            continue
        break
if hız== "q":
    print("GÖRÜŞÜRÜZ!")
    exit()
    
def hız_donusum(ms):
    kmh=ms*3.6
    knot=ms*1.944
    return kmh, knot
kmh, knot = hız_donusum(hız)
if hız !="q":
        while(True):
            yön=(input("Aracın yönü nedir?"))
            try:
                yön=float(yön)
                print(yön)
            except ValueError:
                print("HATALI VERİ GİRDİNİZ")
            else:
                if yön>359 or yön<0:
                    print("HATALI VERİ GİRDİNİZ")
                    continue
                else:
                    break
            break
print(hız, "m/s=", kmh,"km/h=", knot, "knot")

def ana_yön(derece):
    if derece >= 315 or derece <= 44:
        return "KUZEY"
    elif 45 <= derece <= 134:
        return "DOĞU"
    elif 135 <= derece <= 224:
        return "GÜNEY"
    else:
        return "BATI"
print("Aracın yönü", yön, "derece", ana_yön(yön))
