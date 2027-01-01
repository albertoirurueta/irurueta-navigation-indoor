/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.navigation.indoor.radiosource;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.RangingAndRssiReadingLocated2D;
import com.irurueta.navigation.indoor.RangingAndRssiReadingLocated3D;
import com.irurueta.navigation.indoor.RangingReadingLocated2D;
import com.irurueta.navigation.indoor.RangingReadingLocated3D;
import com.irurueta.navigation.indoor.ReadingLocated;
import com.irurueta.navigation.indoor.RssiReadingLocated2D;
import com.irurueta.navigation.indoor.RssiReadingLocated3D;
import com.irurueta.navigation.indoor.Utils;
import com.irurueta.navigation.indoor.WifiAccessPoint;

import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Data and assertions shared by the tests of the radio source estimator builders.
 */
final class BuilderTestData {

    /**
     * Frequency of the radio source expressed in Hz.
     */
    static final double FREQUENCY = 2.4e9;

    /**
     * Transmitted power of the radio source expressed in dBm.
     */
    static final double TRANSMITTED_POWER_DBM = -10.0;

    /**
     * Path loss exponent.
     */
    static final double PATH_LOSS_EXPONENT = 2.0;

    /**
     * Speed of light expressed in m/s.
     */
    private static final double SPEED_OF_LIGHT = 299792458.0;

    /**
     * Maximum distance of the readings to the origin on each axis.
     */
    private static final double MAX_COORDINATE = 30.0;

    /**
     * Located radio source.
     */
    private static final WifiAccessPoint ACCESS_POINT = new WifiAccessPoint("bssid", FREQUENCY);

    /**
     * Constructor.
     */
    private BuilderTestData() {
    }

    /**
     * Gets the true position of the radio source in 2D.
     *
     * @return position of the radio source.
     */
    static Point2D sourcePosition2D() {
        return new InhomogeneousPoint2D(1.0, 2.0);
    }

    /**
     * Gets the true position of the radio source in 3D.
     *
     * @return position of the radio source.
     */
    static Point3D sourcePosition3D() {
        return new InhomogeneousPoint3D(1.0, 2.0, 3.0);
    }

    /**
     * Creates RSSI readings in 2D.
     *
     * @param count number of readings.
     * @return readings.
     */
    static List<RssiReadingLocated2D<WifiAccessPoint>> rssiReadings2D(final int count) {
        final var result = new ArrayList<RssiReadingLocated2D<WifiAccessPoint>>();
        for (final var position : positions2D(count)) {
            result.add(new RssiReadingLocated2D<>(ACCESS_POINT, rssi(position, sourcePosition2D()), position));
        }
        return result;
    }

    /**
     * Creates ranging readings in 2D.
     *
     * @param count number of readings.
     * @return readings.
     */
    static List<RangingReadingLocated2D<WifiAccessPoint>> rangingReadings2D(final int count) {
        final var result = new ArrayList<RangingReadingLocated2D<WifiAccessPoint>>();
        for (final var position : positions2D(count)) {
            result.add(new RangingReadingLocated2D<>(ACCESS_POINT, position.distanceTo(sourcePosition2D()),
                    position));
        }
        return result;
    }

    /**
     * Creates ranging and RSSI readings in 2D.
     *
     * @param count number of readings.
     * @return readings.
     */
    static List<RangingAndRssiReadingLocated2D<WifiAccessPoint>> rangingAndRssiReadings2D(final int count) {
        final var result = new ArrayList<RangingAndRssiReadingLocated2D<WifiAccessPoint>>();
        for (final var position : positions2D(count)) {
            result.add(new RangingAndRssiReadingLocated2D<>(ACCESS_POINT,
                    position.distanceTo(sourcePosition2D()), rssi(position, sourcePosition2D()), position));
        }
        return result;
    }

    /**
     * Creates readings of all kinds in 2D.
     *
     * @param count number of readings of each kind.
     * @return readings.
     */
    static List<ReadingLocated<Point2D>> mixedReadings2D(final int count) {
        final var result = new ArrayList<ReadingLocated<Point2D>>();
        result.addAll(rangingAndRssiReadings2D(count));
        result.addAll(rangingReadings2D(count));
        result.addAll(rssiReadings2D(count));
        return result;
    }

    /**
     * Creates RSSI readings in 3D.
     *
     * @param count number of readings.
     * @return readings.
     */
    static List<RssiReadingLocated3D<WifiAccessPoint>> rssiReadings3D(final int count) {
        final var result = new ArrayList<RssiReadingLocated3D<WifiAccessPoint>>();
        for (final var position : positions3D(count)) {
            result.add(new RssiReadingLocated3D<>(ACCESS_POINT, rssi(position, sourcePosition3D()), position));
        }
        return result;
    }

    /**
     * Creates ranging readings in 3D.
     *
     * @param count number of readings.
     * @return readings.
     */
    static List<RangingReadingLocated3D<WifiAccessPoint>> rangingReadings3D(final int count) {
        final var result = new ArrayList<RangingReadingLocated3D<WifiAccessPoint>>();
        for (final var position : positions3D(count)) {
            result.add(new RangingReadingLocated3D<>(ACCESS_POINT, position.distanceTo(sourcePosition3D()),
                    position));
        }
        return result;
    }

    /**
     * Creates ranging and RSSI readings in 3D.
     *
     * @param count number of readings.
     * @return readings.
     */
    static List<RangingAndRssiReadingLocated3D<WifiAccessPoint>> rangingAndRssiReadings3D(final int count) {
        final var result = new ArrayList<RangingAndRssiReadingLocated3D<WifiAccessPoint>>();
        for (final var position : positions3D(count)) {
            result.add(new RangingAndRssiReadingLocated3D<>(ACCESS_POINT,
                    position.distanceTo(sourcePosition3D()), rssi(position, sourcePosition3D()), position));
        }
        return result;
    }

    /**
     * Creates readings of all kinds in 3D.
     *
     * @param count number of readings of each kind.
     * @return readings.
     */
    static List<ReadingLocated<Point3D>> mixedReadings3D(final int count) {
        final var result = new ArrayList<ReadingLocated<Point3D>>();
        result.addAll(rangingAndRssiReadings3D(count));
        result.addAll(rangingReadings3D(count));
        result.addAll(rssiReadings3D(count));
        return result;
    }

    /**
     * Creates quality scores.
     *
     * @param count number of scores.
     * @return quality scores.
     */
    static double[] scores(final int count) {
        final var random = new Random(2L);
        final var result = new double[count];
        for (var i = 0; i < count; i++) {
            result[i] = 1.0 + random.nextDouble();
        }
        return result;
    }

    /**
     * Checks that two estimators have the same values in all their getters.
     *
     * @param expected expected estimator.
     * @param actual   actual estimator.
     */
    static void assertSameState(final Object expected, final Object actual) {
        assertEquals(expected.getClass(), actual.getClass());
        var checked = 0;
        for (final var method : expected.getClass().getMethods()) {
            if (isGetter(method)) {
                assertTrue(Objects.deepEquals(value(method, expected), value(method, actual)), method.getName());
                checked++;
            }
        }
        assertTrue(checked > 0);
    }

    /**
     * Creates positions where readings are taken.
     *
     * @param count number of positions.
     * @return positions.
     */
    private static List<Point2D> positions2D(final int count) {
        final var random = new Random(1L);
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < count; i++) {
            result.add(new InhomogeneousPoint2D(coordinate(random), coordinate(random)));
        }
        return result;
    }

    /**
     * Creates positions where readings are taken.
     *
     * @param count number of positions.
     * @return positions.
     */
    private static List<Point3D> positions3D(final int count) {
        final var random = new Random(1L);
        final var result = new ArrayList<Point3D>();
        for (var i = 0; i < count; i++) {
            result.add(new InhomogeneousPoint3D(coordinate(random), coordinate(random), coordinate(random)));
        }
        return result;
    }

    /**
     * Indicates whether a method is a getter of the state of an estimator.
     *
     * @param method method to be checked.
     * @return true if method is a getter.
     */
    private static boolean isGetter(final Method method) {
        final var name = method.getName();
        return method.getParameterCount() == 0 && (name.startsWith("get") || name.startsWith("is"))
                && !"getClass".equals(name) && !"getEstimatedRadioSource".equals(name);
    }

    /**
     * Gets value returned by a getter.
     *
     * @param method getter.
     * @param target instance.
     * @return returned value.
     */
    private static Object value(final Method method, final Object target) {
        try {
            return method.invoke(target);
        } catch (final InvocationTargetException e) {
            // getters failing on incomplete estimators must fail in the same way
            return e.getCause().getClass();
        } catch (final IllegalAccessException e) {
            throw new AssertionError(method.getName(), e);
        }
    }

    /**
     * Gets a random coordinate.
     *
     * @param random random generator.
     * @return coordinate.
     */
    private static double coordinate(final Random random) {
        return MAX_COORDINATE * (2.0 * random.nextDouble() - 1.0);
    }

    /**
     * Gets received power at a position.
     *
     * @param position position of the receiver.
     * @param source   position of the radio source.
     * @param <P>      type of point.
     * @return received power expressed in dBm.
     */
    private static <P extends Point<P>> double rssi(final P position, final P source) {
        final var k = Math.pow(SPEED_OF_LIGHT / (4.0 * Math.PI * FREQUENCY), PATH_LOSS_EXPONENT);
        return Utils.powerTodBm(Utils.dBmToPower(TRANSMITTED_POWER_DBM) * k
                / Math.pow(position.distanceTo(source), PATH_LOSS_EXPONENT));
    }
}
