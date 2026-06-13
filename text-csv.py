import csv
from qgis.core import (
    QgsApplication, QgsVectorLayer, QgsFields, QgsField, QgsPointXY,
    QgsGeometry, QgsFeature, QgsCoordinateReferenceSystem,
    QgsVectorFileWriter, QgsWkbTypes, QgsCoordinateTransformContext
)
from PyQt5.QtCore import QVariant

def csv_to_gpkg(csv_path, gpkg_path, layer_name="konumlar"):
    # QGIS'i başlat
    qgs = QgsApplication([], False)
    qgs.initQgis()

    # Alanları tanımla
    fields = QgsFields()
    fields.append(QgsField("latitude", QVariant.Double))
    fields.append(QgsField("longitude", QVariant.Double))
    fields.append(QgsField("heading", QVariant.Double))

    # Koordinat sistemi
    crs = QgsCoordinateReferenceSystem("EPSG:4326")

    # GeoPackage yazıcıyı oluştur
    options = QgsVectorFileWriter.SaveVectorOptions()
    options.driverName = "GPKG"
    options.layerName = layer_name
    options.fileEncoding = "UTF-8"

    writer = QgsVectorFileWriter.create(
        gpkg_path,
        fields,
        QgsWkbTypes.Point,
        crs,
        QgsCoordinateTransformContext(),
        options
    )

    if writer.hasError() != QgsVectorFileWriter.NoError:
        print(f"[ERROR] GeoPackage yazılamadı: {writer.errorMessage()}")
        return

    # CSV'yi oku ve noktaları ekle
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            lat = float(row["lat"])
            lon = float(row["lon"])
            heading = float(row["heading"])

            point = QgsPointXY(lon, lat)
            feature = QgsFeature()
            feature.setGeometry(QgsGeometry.fromPointXY(point))
            feature.setAttributes([lat, lon, heading])
            writer.addFeature(feature)

    del writer
    qgs.exitQgis()

    print(f"[✅] GPKG dosyası oluşturuldu: {gpkg_path}")

# Örnek kullanım
if __name__ == "__main__":
    csv_to_gpkg("gps_log.csv", "gps_log.gpkg")
