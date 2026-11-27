"""Site heading and GNSS-antenna projection for the shared localization stack."""

from datetime import date
import math


class GeoReference:
    def __init__(self, extrinsics, north_reference=None):
        from pygeomag import GeoMag

        self.model = GeoMag()
        self.mount_yaw = extrinsics['imu_link']['rpy'][2]
        self.antenna_x, self.antenna_y, _ = extrinsics['gnss_link']['xyz']
        self.north_reference = north_reference

    def declination(self, fix):
        today = date.today()
        first, next_year = date(today.year, 1, 1), date(today.year + 1, 1, 1)
        year = today.year + (today - first).days / (next_year - first).days
        altitude_km = fix.altitude / 1000 if math.isfinite(fix.altitude) else 0.0
        return self.model.calculate(fix.latitude, fix.longitude, altitude_km, year).d

    def true_yaw(self, fix, magnetic_yaw):
        declination = self.declination(fix)
        true_yaw = magnetic_yaw - self.mount_yaw - math.radians(declination)
        if self.north_reference:
            reference_declination = self.north_reference.get('north_declination_deg')
            delta = (reference_declination - declination) if reference_declination is not None else 0.
            true_yaw = math.pi / 2 + magnetic_yaw - self.north_reference['north_yaw_rad'] + math.radians(delta)
        return true_yaw, declination

    def align(self, fix, magnetic_yaw, map_pose):
        true_yaw, declination = self.true_yaw(fix, magnetic_yaw)
        x, y, yaw = map_pose
        c, s = math.cos(yaw), math.sin(yaw)
        return {
            'latitude': fix.latitude, 'longitude': fix.longitude,
            'yaw': true_yaw - yaw,
            'x': x + c * self.antenna_x - s * self.antenna_y,
            'y': y + s * self.antenna_x + c * self.antenna_y,
            'antenna_x': self.antenna_x, 'antenna_y': self.antenna_y,
            'declination_deg': declination,
        }

    def map_yaw(self, fix, magnetic_yaw, reference):
        true_yaw, _ = self.true_yaw(fix, magnetic_yaw)
        yaw = true_yaw - reference['yaw']
        return math.atan2(math.sin(yaw), math.cos(yaw))

    @staticmethod
    def bearing(reference, map_yaw):
        return (90 - math.degrees(map_yaw + reference['yaw'])) % 360
