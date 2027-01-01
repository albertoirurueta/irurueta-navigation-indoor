/*
 * Copyright (C) 2019 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.indoor.position;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.navigation.indoor.Fingerprint;
import com.irurueta.navigation.indoor.RangingAndRssiFingerprint;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.navigation.indoor.RangingFingerprint;
import com.irurueta.navigation.indoor.RangingReading;
import com.irurueta.navigation.indoor.Reading;
import com.irurueta.navigation.indoor.ReadingType;
import com.irurueta.navigation.indoor.RssiFingerprint;
import com.irurueta.navigation.indoor.RssiReading;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.navigation.indoor.WifiAccessPointLocated2D;
import com.irurueta.statistics.UniformRandomizer;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class ReadingSorterTest {

    private static final double FREQUENCY = 2.4e9; // (Hz)

    private static final int MIN_SOURCES = 3;
    private static final int MAX_SOURCES = 10;

    private static final int MIN_READINGS = 6;
    private static final int MAX_READINGS = 20;

    private static final double MIN_DISTANCE = 1.0;
    private static final double MAX_DISTANCE = 10.0;

    private static final double MIN_RSSI = -100;
    private static final double MAX_RSSI = -50;

    @Test
    void constructor_whenValidAndInvalidArguments_setsValuesOrThrows() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var sourceQualityScores = new double[numSources];
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
        }

        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        final var readingsQualityScores = new double[numReadings];
        for (var i = 0; i < numReadings; i++) {
            final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
            readings.add(new RssiReading<>(sources.getFirst(), rssi));
        }

        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        assertSame(sources, sorter.getSources());
        assertSame(fingerprint, sorter.getFingerprint());
        assertSame(sourceQualityScores, sorter.getSourceQualityScores());
        assertSame(readingsQualityScores, sorter.getFingerprintReadingsQualityScores());
        assertNull(sorter.getSortedSourcesAndReadings());

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new ReadingSorter<>(sources, fingerprint, new double[1],
                readingsQualityScores));
        assertThrows(IllegalArgumentException.class, () -> new ReadingSorter<>(sources, fingerprint,
                sourceQualityScores, new double[1]));
    }

    @Test
    void sort_whenSingleSourceRangingReadingsAndDifferentScores_sortsReadingsByScore() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new RangingFingerprint<WifiAccessPoint, RangingReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        var previousQuality = Double.MAX_VALUE;
        for (var j = 0; j < numReadings; j++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(j);
            assertTrue(previousQuality >= readingWithQualityScore.getQualityScore());
            previousQuality = readingWithQualityScore.getQualityScore();
        }
    }

    @Test
    void sort_whenSingleSourceRangingAndRssiReadingsAndDifferentScores_sortsReadingsByScore() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint =
                new RangingAndRssiFingerprint<WifiAccessPoint, RangingAndRssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        var previousQuality = Double.MAX_VALUE;
        for (var j = 0; j < numReadings; j++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(j);
            assertTrue(previousQuality >= readingWithQualityScore.getQualityScore());
            previousQuality = readingWithQualityScore.getQualityScore();
        }
    }

    @Test
    void sort_whenSingleSourceRssiReadingsAndDifferentScores_sortsReadingsByScore() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        var previousQuality = Double.MAX_VALUE;
        for (var j = 0; j < numReadings; j++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(j);
            assertTrue(previousQuality >= readingWithQualityScore.getQualityScore());
            previousQuality = readingWithQualityScore.getQualityScore();
        }
    }

    @Test
    void sort_whenSingleSourceMixedReadingsAndDifferentScores_sortsByTypeAndScore() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[3 * numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<Reading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new Fingerprint<WifiAccessPoint, Reading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        var previousQuality = Double.MAX_VALUE;
        var previousType = ReadingType.RANGING_READING;
        for (k = 0; k < 3 * numReadings; k++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(k);

            final var type = readingWithQualityScore.getReading().getType();
            if (type != previousType) {
                // check correct order of type changes
                if (type == ReadingType.RANGING_AND_RSSI_READING) {
                    assertEquals(ReadingType.RANGING_READING, previousType);
                }
                if (type == ReadingType.RSSI_READING) {
                    assertEquals(ReadingType.RANGING_AND_RSSI_READING, previousType);
                }

                // when type changes reset quality score
                previousQuality = Double.MAX_VALUE;
                previousType = readingWithQualityScore.getReading().getType();
            }

            assertTrue(previousQuality >= readingWithQualityScore.getQualityScore());
            previousQuality = readingWithQualityScore.getQualityScore();
        }
    }

    @Test
    void sort_whenSingleSourceRangingReadingsAndSameScores_keepsReadingOrder() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new RangingFingerprint<WifiAccessPoint, RangingReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        for (var j = 0; j < numReadings; j++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(j);
            assertSame(readingWithQualityScore.getReading(), readings.get(j));
        }
    }

    @Test
    void sort_whenSingleSourceRangingAndRssiReadingsAndSameScores_keepsReadingOrder() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RangingAndRssiReading<WifiAccessPoint>(accessPoint, distance, rssi));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint =
                new RangingAndRssiFingerprint<WifiAccessPoint, RangingAndRssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        for (var j = 0; j < numReadings; j++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(j);
            assertSame(readingWithQualityScore.getReading(), readings.get(j));
        }
    }

    @Test
    void sort_whenSingleSourceRssiReadingsAndSameScores_keepsReadingOrder() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        for (var j = 0; j < numReadings; j++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(j);
            assertSame(readingWithQualityScore.getReading(), readings.get(j));
        }
    }

    @Test
    void sort_whenSingleSourceMixedReadingsAndSameScores_sortsByType() {
        final var randomizer = new UniformRandomizer();
        final var numSources = 1;
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[3 * numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<Reading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new Fingerprint<WifiAccessPoint, Reading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(1, result.size());

        var previousType = ReadingType.RANGING_READING;
        for (k = 0; k < 3 * numReadings; k++) {
            final var readingWithQualityScore = result.getFirst().getReadingsWithQualityScores().get(k);

            final var type = readingWithQualityScore.getReading().getType();
            if (type != previousType) {
                // check correct order of type changes
                if (type == ReadingType.RANGING_AND_RSSI_READING) {
                    assertEquals(ReadingType.RANGING_READING, previousType);
                }
                if (type == ReadingType.RSSI_READING) {
                    assertEquals(ReadingType.RANGING_AND_RSSI_READING, previousType);
                }

                // when type changes reset quality score
                previousType = readingWithQualityScore.getReading().getType();
            }

            assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
        }
    }

    @Test
    void sort_whenRangingReadingsWithDifferentSourceAndDifferentReadingScores_sortsSourcesAndReadings() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new RangingFingerprint<WifiAccessPoint, RangingReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            var previousReadingQuality = Double.MAX_VALUE;
            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenRangingAndRssiReadingsWithDifferentSourceAndDifferentReadingScores_sortsSourcesAndReadings() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint =
                new RangingAndRssiFingerprint<WifiAccessPoint, RangingAndRssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            var previousReadingQuality = Double.MAX_VALUE;
            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenRssiReadingsWithDifferentSourceAndDifferentReadingScores_sortsSourcesAndReadings() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            var previousReadingQuality = Double.MAX_VALUE;
            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenMixedReadingsWithDifferentSourceAndDifferentReadingScores_sortsBySourceTypeAndScore() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[3 * numSources * numReadings];

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<Reading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new Fingerprint<WifiAccessPoint, Reading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            var previousReadingQuality = Double.MAX_VALUE;
            var previousType = ReadingType.RANGING_READING;
            for (k = 0; k < 3 * numReadings; k++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(k);

                final var type = readingWithQualityScore.getReading().getType();
                if (type != previousType) {
                    // check correct order of type changes
                    if (type == ReadingType.RANGING_AND_RSSI_READING) {
                        assertEquals(ReadingType.RANGING_READING, previousType);
                    }
                    if (type == ReadingType.RSSI_READING) {
                        assertEquals(ReadingType.RANGING_AND_RSSI_READING, previousType);
                    }

                    // when type changes reset quality score
                    previousReadingQuality = Double.MAX_VALUE;
                    previousType = readingWithQualityScore.getReading().getType();
                }

                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenRangingReadingsWithDifferentSourceAndSameReadingScores_sortsSources() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new RangingFingerprint<WifiAccessPoint, RangingReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenRangingAndRssiReadingsWithDifferentSourceAndSameReadingScores_sortsSources() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint =
                new RangingAndRssiFingerprint<WifiAccessPoint, RangingAndRssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenRssiReadingsWithDifferentSourceAndSameReadingScores_sortsSources() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenMixedReadingsWithDifferentSourceAndSameReadingScores_sortsBySourceAndType() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[3 * numSources * numReadings];
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<Reading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = randomizer.nextDouble();

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new Fingerprint<WifiAccessPoint, Reading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        var previousSourceQuality = Double.MAX_VALUE;
        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertTrue(previousSourceQuality >= sourceWithQualityScore.getQualityScore());
            previousSourceQuality = sourceWithQualityScore.getQualityScore();

            var previousType = ReadingType.RANGING_READING;
            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);

                final var type = readingWithQualityScore.getReading().getType();
                if (type != previousType) {
                    // check correct order of type changes
                    if (type == ReadingType.RANGING_AND_RSSI_READING) {
                        assertEquals(ReadingType.RANGING_READING, previousType);
                    }
                    if (type == ReadingType.RSSI_READING) {
                        assertEquals(ReadingType.RANGING_AND_RSSI_READING, previousType);
                    }

                    // when type changes reset quality score
                    previousType = readingWithQualityScore.getReading().getType();
                }

                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenRangingReadingsWithSameSourceAndDifferentReadingScores_sortsReadings() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new RangingFingerprint<WifiAccessPoint, RangingReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            var previousReadingQuality = Double.MAX_VALUE;
            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenRangingAndRssiReadingsWithSameSourceAndDifferentReadingScores_sortsReadings() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint =
                new RangingAndRssiFingerprint<WifiAccessPoint, RangingAndRssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            var previousReadingQuality = Double.MAX_VALUE;
            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenRssiReadingsWithSameSourceAndDifferentReadingScores_sortsReadings() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            var previousReadingQuality = Double.MAX_VALUE;
            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenMixedReadingsWithSameSourceAndDifferentReadingScores_sortsByTypeAndScore() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[3 * numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<Reading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
                readingsQualityScores[k] = randomizer.nextDouble();
                k++;
            }
        }

        final var fingerprint = new Fingerprint<WifiAccessPoint, Reading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            var previousReadingQuality = Double.MAX_VALUE;
            var previousType = ReadingType.RANGING_READING;
            for (k = 0; k < 3 * numReadings; k++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(k);

                final var type = readingWithQualityScore.getReading().getType();
                if (type != previousType) {
                    // check correct order of type changes
                    if (type == ReadingType.RANGING_AND_RSSI_READING) {
                        assertEquals(ReadingType.RANGING_READING, previousType);
                    }
                    if (type == ReadingType.RSSI_READING) {
                        assertEquals(ReadingType.RANGING_AND_RSSI_READING, previousType);
                    }

                    // when type changes reset quality score
                    previousReadingQuality = Double.MAX_VALUE;
                    previousType = readingWithQualityScore.getReading().getType();
                }

                assertTrue(previousReadingQuality >= readingWithQualityScore.getQualityScore());
                previousReadingQuality = readingWithQualityScore.getQualityScore();
            }
        }
    }

    @Test
    void sort_whenRangingReadingsWithSameSourceAndSameReadingScores_keepsSourceOrder() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new RangingFingerprint<WifiAccessPoint, RangingReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenRangingAndRssiReadingsWithSameSourceAndSameReadingScores_keepsSourceOrder() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint =
                new RangingAndRssiFingerprint<WifiAccessPoint, RangingAndRssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenRssiReadingsWithSameSourceAndSameReadingScores_keepsSourceOrder() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            for (var j = 0; j < numReadings; j++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(j);
                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenMixedReadingsWithSameSourceAndSameReadingScores_sortsByType() {
        final var randomizer = new UniformRandomizer();
        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);
        final var numReadings = randomizer.nextInt(MIN_READINGS, MAX_READINGS);

        final var sourceQualityScores = new double[numSources];
        final var readingsQualityScores = new double[3 * numSources * numReadings];
        final var sourceQualityScoreValue = randomizer.nextDouble();
        final var readingQualityScoreValue = randomizer.nextDouble();

        final var sources = new ArrayList<WifiAccessPointLocated2D>();
        final var readings = new ArrayList<Reading<WifiAccessPoint>>();
        var k = 0;
        for (var i = 0; i < numSources; i++) {
            final var accessPoint = new WifiAccessPointLocated2D("id" + i, FREQUENCY, new InhomogeneousPoint2D());
            sources.add(accessPoint);
            sourceQualityScores[i] = sourceQualityScoreValue;

            for (var j = 0; j < numReadings; j++) {
                final var distance = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
                final var rssi = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                readings.add(new RssiReading<>(accessPoint, rssi));
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
                readings.add(new RangingReading<>(accessPoint, distance));

                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
                readingsQualityScores[k] = readingQualityScoreValue;
                k++;
            }
        }

        final var fingerprint = new Fingerprint<WifiAccessPoint, Reading<WifiAccessPoint>>();
        fingerprint.setReadings(readings);

        final var sorter = new ReadingSorter<>(sources, fingerprint, sourceQualityScores, readingsQualityScores);

        sorter.sort();

        // check order
        final var result = sorter.getSortedSourcesAndReadings();

        assertEquals(result.size(), numSources);

        for (var i = 0; i < numSources; i++) {
            final var sourceWithQualityScore = result.get(i);
            assertSame(sourceWithQualityScore.getSource(), sources.get(i));
            assertEquals(sourceWithQualityScore.getQualityScore(), sourceQualityScoreValue, 0.0);

            var previousType = ReadingType.RANGING_READING;
            for (k = 0; k < 3 * numReadings; k++) {
                final var readingWithQualityScore = sourceWithQualityScore.getReadingsWithQualityScores().get(k);

                final var type = readingWithQualityScore.getReading().getType();
                if (type != previousType) {
                    // check correct order of type changes
                    if (type == ReadingType.RANGING_AND_RSSI_READING) {
                        assertEquals(ReadingType.RANGING_READING, previousType);
                    }
                    if (type == ReadingType.RSSI_READING) {
                        assertEquals(ReadingType.RANGING_AND_RSSI_READING, previousType);
                    }

                    // when type changes reset quality score
                    previousType = readingWithQualityScore.getReading().getType();
                }

                assertEquals(readingQualityScoreValue, readingWithQualityScore.getQualityScore(), 0.0);
            }
        }
    }

    @Test
    void sort_whenAllReadingsBelongToASource_keepsOriginalPositions() {
        final var source = new WifiAccessPointLocated2D("id", FREQUENCY, new InhomogeneousPoint2D());
        final var readings = List.of(
                new RssiReading<WifiAccessPoint>(source, MIN_RSSI),
                new RssiReading<WifiAccessPoint>(source, MAX_RSSI));
        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>(readings);
        final var sorter = new ReadingSorter<>(List.of(source), fingerprint, new double[1], new double[]{1.0, 2.0});

        sorter.sort();

        final var sortedReadings = sorter.getSortedSourcesAndReadings().getFirst().getReadingsWithQualityScores();
        assertEquals(1, sortedReadings.getFirst().getPosition());
        assertSame(readings.getLast(), sortedReadings.getFirst().getReading());
        assertEquals(0, sortedReadings.getLast().getPosition());
        assertSame(readings.getFirst(), sortedReadings.getLast().getReading());
    }
}
