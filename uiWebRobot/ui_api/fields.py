"""Read access to the zone files (`fields/*.txt` and the `field.txt` link)."""
import os
from urllib.parse import unquote


class FieldStore:

    def __init__(self, fields_dir, current_link):
        self.__fields_dir = fields_dir
        self.__current_link = current_link

    def names(self):
        try:
            files = os.listdir(self.__fields_dir)
        except OSError:
            return []
        names = [unquote(f[:-len(".txt")], encoding="utf-8")
                 for f in files if f.endswith(".txt")]
        return sorted(names, key=str.casefold)

    def current(self):
        # A dangling link still names a zone: only report a zone that exists.
        target = os.path.basename(os.path.realpath(self.__current_link))
        if not target.endswith(".txt"):
            return None
        name = unquote(target[:-len(".txt")], encoding="utf-8")
        return name if name in self.names() else None

    def all(self):
        """Every zone with its closed outline as [longitude, latitude] points."""
        fields = []
        try:
            files = os.listdir(self.__fields_dir)
        except OSError:
            files = []
        for file_name in files:
            if file_name.endswith(".txt"):
                fields.append({
                    "name": unquote(file_name[:-len(".txt")], encoding="utf-8"),
                    "points": self.__read(os.path.join(self.__fields_dir, file_name))
                })
        return sorted(fields, key=lambda field: field["name"].casefold())

    @staticmethod
    def __read(path):
        points = []
        try:
            with open(path, encoding="utf-8") as file:
                for line in file:
                    values = line.split()
                    if len(values) >= 2:
                        points.append([float(values[1]), float(values[0])])
        except (OSError, ValueError):
            return []
        if points:
            points.append(points[0])
        return points
