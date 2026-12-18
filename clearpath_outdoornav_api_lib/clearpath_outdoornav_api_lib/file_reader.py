#!/usr/bin/python3

import csv
import json
import math
import os
import xml.etree.ElementTree as ET

import yaml

SUPPORTED_EXTENSIONS = ('.csv', '.yaml', '.yml', '.json', '.geojson', '.kml', '.gpx')


def read_path(path, csv_prefix='path', key='path_points', label='path'):
    """
    Read an ordered latitude/longitude path from a file.

    CSV files use {csv_prefix}_latitude and {csv_prefix}_longitude columns.
    YAML/JSON files use a {key} list of latitude/longitude mappings. GeoJSON and
    KML files must contain exactly one LineString, and GPX files must contain
    exactly one track segment or route.
    """
    path = os.path.expanduser(path)
    extension = _get_extension(path)
    if extension == '.csv':
        points = _read_csv_path(path, csv_prefix, label)
    elif extension in ('.yaml', '.yml', '.json'):
        points = [_read_coordinate(item, f'{key}[{i}]', path)
                  for i, item in enumerate(_read_list(_read_structured_file(path), key, path))]
    elif extension == '.geojson':
        points = _read_geojson_path(path, label)
    elif extension == '.kml':
        points = _read_kml_path(path, label)
    else:
        points = _read_gpx_path(path, label)

    if len(points) < 2:
        raise ValueError(f'{path}: {label} must contain at least 2 points')
    return points


def read_points(path, csv_prefix='point', key='points', default_name='Point', label='point'):
    """
    Read named latitude/longitude points from a file.

    CSV files use {csv_prefix}_latitude, {csv_prefix}_longitude and optional
    {csv_prefix}_name columns. YAML/JSON files use a {key} list of mappings with
    latitude, longitude and optional name fields. GeoJSON files use Point
    features, KML files use Point placemarks, and GPX files use wpt elements.
    Missing names are generated from default_name.
    """
    path = os.path.expanduser(path)
    extension = _get_extension(path)
    if extension == '.csv':
        points = _read_csv_points(path, csv_prefix, default_name, label)
    elif extension in ('.yaml', '.yml', '.json'):
        items = _read_list(_read_structured_file(path), key, path)
        points = [_read_named_coordinate(item, f'{default_name} {i}', f'{key}[{i - 1}]', path)
                  for i, item in enumerate(items, 1)]
    elif extension == '.geojson':
        points = _read_geojson_points(path, default_name)
    elif extension == '.kml':
        points = _read_kml_points(path, default_name)
    else:
        points = _read_gpx_points(path, default_name)

    if not points:
        raise ValueError(f'{path}: file must contain at least 1 {label}')
    return points


def _get_extension(path):
    extension = os.path.splitext(path)[1].lower()
    if extension not in SUPPORTED_EXTENSIONS:
        raise ValueError(f'{path}: unsupported file type; use one of {", ".join(SUPPORTED_EXTENSIONS)}')
    return extension


def _validate_coordinate(latitude, longitude, location, path):
    try:
        latitude = float(latitude)
        longitude = float(longitude)
    except (TypeError, ValueError):
        raise ValueError(f'{path}: {location}: latitude and longitude must be numbers') from None

    if not math.isfinite(latitude) or not -90.0 <= latitude <= 90.0:
        raise ValueError(f'{path}: {location}: latitude must be between -90 and 90')
    if not math.isfinite(longitude) or not -180.0 <= longitude <= 180.0:
        raise ValueError(f'{path}: {location}: longitude must be between -180 and 180')
    return latitude, longitude


def _read_coordinate(item, location, path):
    if not isinstance(item, dict):
        raise ValueError(f'{path}: {location}: expected latitude and longitude fields')
    return _validate_coordinate(item.get('latitude'), item.get('longitude'), location, path)


def _read_named_coordinate(item, default_name, location, path):
    latitude, longitude = _read_coordinate(item, location, path)
    name = str(item.get('name') or '').strip() or default_name
    return name, latitude, longitude


def _read_csv(path, required_columns):
    with open(path, newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            raise ValueError(f'{path}: CSV file is empty')

        columns = [(column or '').strip().lower() for column in reader.fieldnames]
        missing_columns = [column for column in required_columns if column not in columns]
        if missing_columns:
            raise ValueError(f'{path}: missing CSV column(s): {", ".join(missing_columns)}')

        rows = []
        for row in reader:
            values = {(key or '').strip().lower(): (value or '').strip() for key, value in row.items() if key is not None}
            if any(values.values()):
                rows.append((reader.line_num, values))
        return rows


def _read_csv_path(path, prefix, label):
    latitude_column = f'{prefix}_latitude'
    longitude_column = f'{prefix}_longitude'
    points = []
    for line, row in _read_csv(path, (latitude_column, longitude_column)):
        if row.get(latitude_column) or row.get(longitude_column):
            points.append(_validate_coordinate(
                row.get(latitude_column), row.get(longitude_column), f'row {line} {label}', path))
    return points


def _read_csv_points(path, prefix, default_name, label):
    name_column = f'{prefix}_name'
    latitude_column = f'{prefix}_latitude'
    longitude_column = f'{prefix}_longitude'
    points = []
    for line, row in _read_csv(path, (latitude_column, longitude_column)):
        if row.get(name_column) or row.get(latitude_column) or row.get(longitude_column):
            latitude, longitude = _validate_coordinate(
                row.get(latitude_column), row.get(longitude_column), f'row {line} {label}', path)
            points.append((row.get(name_column) or f'{default_name} {len(points) + 1}', latitude, longitude))
    return points


def _read_structured_file(path):
    with open(path, encoding='utf-8') as f:
        try:
            return json.load(f) if path.lower().endswith(('.json', '.geojson')) else yaml.safe_load(f)
        except (json.JSONDecodeError, yaml.YAMLError) as e:
            raise ValueError(f'{path}: invalid file: {e}') from None


def _read_list(data, key, path):
    if not isinstance(data, dict) or not isinstance(data.get(key), list):
        raise ValueError(f'{path}: expected a "{key}" list')
    return data[key]


def _read_geojson_features(path):
    data = _read_structured_file(path)
    if isinstance(data, dict) and data.get('type') == 'FeatureCollection' and isinstance(data.get('features'), list):
        return data['features']
    if isinstance(data, dict) and data.get('type') == 'Feature':
        return [data]
    raise ValueError(f'{path}: expected a GeoJSON FeatureCollection or Feature')


def _read_geojson_coordinate(coordinate, location, path):
    if not isinstance(coordinate, list) or len(coordinate) < 2:
        raise ValueError(f'{path}: {location}: expected [longitude, latitude]')
    return _validate_coordinate(coordinate[1], coordinate[0], location, path)


def _read_geojson_path(path, label):
    line_strings = [
        (i, feature['geometry']) for i, feature in enumerate(_read_geojson_features(path))
        if isinstance(feature, dict) and isinstance(feature.get('geometry'), dict) and
        feature['geometry'].get('type') == 'LineString'
    ]
    if len(line_strings) != 1:
        raise ValueError(f'{path}: GeoJSON must contain exactly 1 LineString {label}')

    feature_index, geometry = line_strings[0]
    coordinates = geometry.get('coordinates')
    if not isinstance(coordinates, list):
        raise ValueError(f'{path}: features[{feature_index}]: LineString coordinates must be a list')
    return [_read_geojson_coordinate(coordinate, f'features[{feature_index}].coordinates[{i}]', path)
            for i, coordinate in enumerate(coordinates)]


def _read_geojson_points(path, default_name):
    points = []
    for i, feature in enumerate(_read_geojson_features(path)):
        geometry = feature.get('geometry') if isinstance(feature, dict) else None
        if not isinstance(geometry, dict) or geometry.get('type') != 'Point':
            continue

        latitude, longitude = _read_geojson_coordinate(geometry.get('coordinates'), f'features[{i}]', path)
        properties = feature.get('properties') if isinstance(feature.get('properties'), dict) else {}
        name = str(properties.get('name') or '').strip() or f'{default_name} {len(points) + 1}'
        points.append((name, latitude, longitude))
    return points


def _read_xml(path):
    try:
        return ET.parse(path).getroot()
    except ET.ParseError as e:
        raise ValueError(f'{path}: invalid XML: {e}') from None


def _local_name(element):
    return element.tag.rsplit('}', 1)[-1]


def _children(element, name):
    return [child for child in element if _local_name(child) == name]


def _descendants(element, name):
    return [child for child in element.iter() if _local_name(child) == name]


def _child_text(element, name):
    children = _children(element, name)
    return (children[0].text or '').strip() if children else ''


def _read_kml_coordinates(element, location, path):
    coordinates = _descendants(element, 'coordinates')
    if len(coordinates) != 1:
        raise ValueError(f'{path}: {location}: expected 1 coordinates element')

    points = []
    for i, value in enumerate((coordinates[0].text or '').split()):
        parts = value.split(',')
        if len(parts) < 2:
            raise ValueError(f'{path}: {location}.coordinates[{i}]: expected longitude,latitude')
        points.append(_validate_coordinate(parts[1], parts[0], f'{location}.coordinates[{i}]', path))
    return points


def _read_kml_path(path, label):
    line_strings = _descendants(_read_xml(path), 'LineString')
    if len(line_strings) != 1:
        raise ValueError(f'{path}: KML must contain exactly 1 LineString {label}')
    return _read_kml_coordinates(line_strings[0], 'LineString', path)


def _read_kml_points(path, default_name):
    points = []
    for i, placemark in enumerate(_descendants(_read_xml(path), 'Placemark')):
        for point in _descendants(placemark, 'Point'):
            coordinates = _read_kml_coordinates(point, f'Placemark[{i}].Point', path)
            if len(coordinates) != 1:
                raise ValueError(f'{path}: Placemark[{i}].Point: expected exactly 1 coordinate')
            name = _child_text(placemark, 'name') or f'{default_name} {len(points) + 1}'
            points.append((name, *coordinates[0]))
    return points


def _read_gpx_point(element, location, path):
    return _validate_coordinate(element.get('lat'), element.get('lon'), location, path)


def _read_gpx_path(path, label):
    root = _read_xml(path)
    track_segments = [segment for track in _children(root, 'trk') for segment in _children(track, 'trkseg')]
    routes = _children(root, 'rte')
    if len(track_segments) + len(routes) != 1:
        raise ValueError(f'{path}: GPX must contain exactly 1 track segment or route for the {label}')

    if track_segments:
        return [_read_gpx_point(point, f'trkseg.trkpt[{i}]', path)
                for i, point in enumerate(_children(track_segments[0], 'trkpt'))]
    return [_read_gpx_point(point, f'rte.rtept[{i}]', path) for i, point in enumerate(_children(routes[0], 'rtept'))]


def _read_gpx_points(path, default_name):
    points = []
    for i, point in enumerate(_children(_read_xml(path), 'wpt'), 1):
        latitude, longitude = _read_gpx_point(point, f'wpt[{i - 1}]', path)
        points.append((_child_text(point, 'name') or f'{default_name} {i}', latitude, longitude))
    return points
