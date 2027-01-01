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

import com.irurueta.navigation.LockedException;

/**
 * Call to a setter of an estimator, stored by a builder until the estimator is built.
 *
 * @param <E> type of estimator.
 */
@FunctionalInterface
interface BuilderSetting<E> {

    /**
     * Calls the setter on provided estimator.
     *
     * @param estimator estimator being built.
     * @throws LockedException if estimator is locked, which cannot happen on a new instance.
     */
    void applyTo(E estimator) throws LockedException;
}
