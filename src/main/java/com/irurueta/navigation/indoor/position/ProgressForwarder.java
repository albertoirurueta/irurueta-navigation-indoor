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
package com.irurueta.navigation.indoor.position;

/**
 * Receives the progress of one of the internal estimators of a sequential estimator.
 */
@FunctionalInterface
interface ProgressForwarder {

    /**
     * Forwards a progress change.
     *
     * @param progress progress of the internal estimator, between 0.0 and 1.0.
     */
    void forward(float progress);
}
