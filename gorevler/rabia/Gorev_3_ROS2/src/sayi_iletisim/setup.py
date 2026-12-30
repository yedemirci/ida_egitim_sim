from setuptools import setup

ad = "sayi_iletisim"
setup(
    name=ad, version="0.1.0", packages=[ad],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + ad]),
        ("share/" + ad, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "yayinci = sayi_iletisim.yayinci:main",
        "dinleyici = sayi_iletisim.dinleyici:main",
    ]},
)
