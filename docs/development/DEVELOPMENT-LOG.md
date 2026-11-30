# TruckVision 360 — журнал разработки

Этот журнал ведётся последовательно. Каждая запись должна содержать дату, изменённые файлы, суть изменения, тесты и их фактический результат, оставшиеся проблемы и следующий шаг.

## 2026-11-24 — создание журнала и точки восстановления

- Создана папка `docs/development/` для сохранения контекста разработки.
- Зафиксировано, что работа продолжается в существующем репозитории, а не начинается заново.
- По имеющейся документации подтверждены направления реализации: кинематическая модель автопоезда, планировщик, геометрические проверки, измерение ворот камерой, диагностика зазоров и чек-лист iPhone.
- В качестве нерешённых для повторной проверки симптомов записаны пустой экран после построения маршрута и незапускающийся виртуальный автопроезд. Их текущая воспроизводимость пока не проверена.
- Ручные испытания на реальном iPhone не объявляются пройденными только на основании наличия чек-листа.

### Следующий шаг
Проверить актуальную структуру и последние коммиты `main`, открыть приложение на iPhone, воспроизвести оба симптома и записать фактический результат. Затем обновить этот журнал и `PROJECT-STATUS.md`.


## 2026-11-24 — разбор скриншота автопроезда

- На скриншоте маршрут уже рассчитан: показано сообщение «Найден консервативный вариант с увеличенным запасом зазора».
- В выпадающем списке «Выбор найденной траектории» всё ещё стоит placeholder «Выберите консервативный вариант…».
- В коде `truckvision.js` обработчик пустого выбора очищает `plannedRoute` и `routeAssessment`; обработчик кнопки автопроезда требует оба значения. Поэтому при оставленном placeholder автопроезд не стартует, даже если сам путь найден.
- Следующий шаг проверки на iPhone: выбрать консервативный вариант в списке, дождаться повторной проверки, затем нажать «Автоматически проехать». Если после выбора будет сообщение о блокировке, зафиксировать его точный текст и исследовать соответствующий критерий; код пока не менять.


## 2026-11-24 — успешный ручной тест виртуального автопроезда

- Изменения в рабочем коде для этого теста не потребовались.
- Пользователь выбрал в списке «Консервативный вариант 1».
- Интерфейс подтвердил: «Виртуальный автопроезд начат на малой скорости».
- На экране отображалась оценка: низкая сложность; длина маршрута 21,6 м; пиковый угол сочленения 0,0°; минимальный эффективный зазор 1,06 м.
- Пользователь подтвердил, что фура начала движение, ехала ровно и полностью прошла маршрут.
- Результат: ручной тест виртуального автопроезда пройден в текущей конфигурации. Это не испытание реального грузовика и не гарантия безопасности реального манёвра.
- Важное условие запуска: после расчёта выбрать найденный консервативный вариант в выпадающем списке; без выбора активная траектория не назначается.

### Следующий шаг
Сохранить это состояние как контрольную точку и продолжить работу над измерением ворот и оценкой сложности манёвра, не переписывая работающий автопроезд.


## 2026-11-24 — согласована концепция универсального мобильного интерфейса

- Пользователь подтвердил, что ранее показанный визуальный стиль ему подходит; требуется адаптировать его для телефона, а не придумывать новый дизайн.
- Уточнено ключевое требование: TruckVision 360 остаётся одним универсальным приложением для телефона, планшета и других размеров экранов. Планшет не является обязательным устройством.
- Для телефона предусмотрены компактная вертикальная компоновка и расширенная горизонтальная компоновка; на планшетах интерфейс использует дополнительную площадь.
- Согласована широкая полоса/коридор траектории по занимаемой площади всего автопоезда, включая срез траектории полуприцепа, с индикацией боковых запасов.
- Добавлен документ `docs/development/RESPONSIVE-UI-CONCEPT.md` с принципами компоновки и поэтапной реализацией.
- Код приложения в этой записи не менялся; изображения остаются концептами, не работающими экранами.

### Следующий шаг
Изучить текущую разметку и стили существующего приложения, определить минимальные изменения для адаптивной компоновки и широкого коридора, сохраняя рабочую физическую модель и автопроезд.


## 2026-11-24 — первый шаг новой оболочки приложения

- В `index.html` добавлена адаптивная верхняя навигация: «Манёвр», «Карта», «Окружение», «Измерения», «Настройки».
- Навигация прокручивает к соответствующим уже существующим рабочим блокам; активный раздел подсвечивается по текущей позиции страницы.
- Добавлены точки перехода к существующим блокам, не удаляя их и не меняя их идентификаторы.
- Сохранены подключения `vehicle-physics.js`, `articulated-planner.js`, `truckvision.js`, `voice.js`, `camera-geometry.js` и `camera-measure.js`.
- Изменение проверено повторным чтением `index.html` из GitHub: навигация и все перечисленные подключения присутствуют.
- Это первый этап оболочки/навигации, а не завершённый редизайн: существующие инструменты пока остаются на общей странице. Физика, планировщик и автопроезд не менялись. Требуется ручная проверка в Safari на телефоне, включая обновление PWA-кэша.

- Версия кэша Service Worker повышена с `truckvision360-v62` до `truckvision360-v63`, чтобы браузер получил обновлённую оболочку приложения при следующем обновлении Service Worker.


## 2026-11-24 — навигация превращена в отдельные экраны

- Исправлено поведение верхней навигации: теперь она переключает видимые разделы, а не только прокручивает длинную страницу к якорю.
- Выделены экраны «Манёвр», «Окружение», «Измерения» и «Настройки». Пункт «Карта» открывает рабочую карту/вид сверху в разделе «Манёвр».
- Неактивные экраны скрываются; выбранный раздел подсвечивается.
- Существующие элементы управления и их ID сохранены, включая движение, построение/автопроезд, настройки, камеру и калибровку.
- Подключения физических модулей, планировщика, голосового помощника и измерения камеры оставлены без изменений.
- Ручное тестирование в Safari ещё требуется. Это структурный этап интерфейса, не подтверждение полного визуального соответствия концепту.
- Кэш Service Worker обновлён до `truckvision360-v64`.


## 2026-11-24 — первый визуальный проход экрана «Манёвр»

- В `index.html` оформлена верхняя зона экрана «Манёвр»: заголовок, статус движения, отдельная рамка рабочей области вида сверху.
- Органы управления рулём, движением, тормозом, сбросом и центрированием собраны в адаптивную сетку с крупными зонами нажатия.
- Подсказка помощника визуально выделена отдельным блоком.
- Добавлена адаптация для телефона в горизонтальной ориентации с ограничением высоты холста, чтобы основные элементы помещались на экране.
- Все прежние ID элементов управления сохранены; физическая модель, отрисовка, планировщик и автопроезд не менялись.
- Это начальный визуальный слой. Широкий коридор траектории автопоезда ещё не реализован в этом коммите; его нужно добавить отдельно, используя реальные контуры и состояния планировщика, а не декоративную полосу.
- Кэш Service Worker обновлён до `truckvision360-v65`.
- Требуется ручная проверка на Safari: портретный и альбомный режимы, управление и автопроезд.


## 2026-11-24 — первый расчётный коридор габарита автопоезда

- В truckvision.js добавлена отрисовка широкого swept-envelope коридора по последовательности полных состояний автопоезда.
- Для каждого состояния используются общие контуры из vehicle-physics.js: тягач, кабина и полуприцеп с его собственным углом сочленения. Между соседними состояниями соединяются соответствующие грани контуров, поэтому поворот и срезание полуприцепом учитываются геометрически.
- Коридор строится отдельно для рассчитанного маршрута и для уже пройденной истории движения; история теперь сохраняет также углы тягача и полуприцепа.
- Цвет участка зависит от минимального геометрического зазора до расширенных контуров препятствий с учётом заданного резерва неопределённости: менее 0,45 м — красный, менее 1 м — жёлтый, больше — бирюзово-зелёный. При выключенной проверке препятствий цвет нейтральный.
- В index.html добавлена легенда коридора и пояснение, что цвета не являются подтверждением безопасности.
- Физическая модель и алгоритм планирования не изменялись; добавлен только слой визуализации поверх их состояний.
- Service Worker cache обновлён до truckvision360-v66.
- Изменения сохранены в GitHub. Синтаксис truckvision.js и sw.js проверен парсингом JavaScript без ошибок. Для мобильной производительности отрисовка ограничена 240 выборочными состояниями на каждый коридор. Реальную отрисовку и производительность ещё нужно проверить вручную на iPhone Safari: прямой маршрут, поворот, задний ход, переключение/удаление маршрута, включение и выключение препятствий. Пока это первый визуальный этап; корректность геометрического объединения оболочки на резких поворотах требует ручной проверки.

### Следующий шаг
Проверить новый коридор на поворотах и в заднем ходе, затем улучшить непрерывность/точность боковых границ и подписи минимальных зазоров, если тест выявит необходимость.


## 2026-11-24 — понятная панель рекомендации по началу манёвра

- В index.html добавлена отдельная компактная карточка «Рекомендация по манёвру» на экране «Окружение».
- После успешного расчёта карточка отдельно показывает уровень сложности, начальную передачу (вперёд/назад), первое рулевое действие и расстояние до него, причины оценки, пиковый угол сочленения и эффективный зазор.
- Рекомендация поясняет статус сравнения: предпочтительный вариант среди найденных кандидатов либо предварительный результат при единственном найденном кандидате. Эвристическое сравнение не объявляется вероятностью безопасности или глобальным оптимумом.
- Если варианты близки, карточка явно сообщает, что сторона не выбрана, показывает найденные альтернативы и не выдаёт ложную однозначную команду. После ручного выбора альтернативы карточка пересчитывает стартовое действие и повторную оценку.
- Существующая физическая модель, планировщик и алгоритм автопроезда не изменялись. Обновлён cache Service Worker до truckvision360-v71; версия truckvision.js в index.html обновлена.
- Требуется проверка синтаксиса и ручной тест в Safari: успешный маршрут, неоднозначные варианты, выбор альтернативы, удаление маршрута и случай, когда путь не найден. Это улучшение представления уже существующего анализа, а не новая независимая модель безопасности.


## 2026-11-24 — первый этап регистрации препятствий по камере

- В разделе «Измерения» добавлен режим камеры для отметки четырёх углов основания прямоугольного препятствия после калибровки в той же плоскости пола.
- Размеры основания и их локальная оценка чувствительности 1σ рассчитываются существующей перспективной геометрией; результат отклоняется при плохой обусловленности калибровки или заметно непрямоугольной форме.
- Центр и ориентация препятствия на карте вводятся вручную: камера пока не определяет мировую позу объекта и не выполняет автоматическое распознавание.
- Препятствие добавляется как ориентированный выпуклый многоугольник и участвует в отрисовке, проверке зазора и поиске маршрута. Измерительная неопределённость учитывается предварительным изотропным расширением на 2σ по большей из двух оценок размеров; это приблизительная оболочка, а не сертифицированная граница.
- Добавлено удаление объектов, добавленных камерой; исходные тестовые объекты не удаляются. После добавления/удаления ранее рассчитанный маршрут инвалидируется.
- Обновлены версии truckvision.js и camera-measure.js в index.html; Service Worker cache обновлён до truckvision360-v74. Текст камеры уточняет, что эталон для препятствия должен лежать в плоскости пола.
- Требуются автоматические проверки GitHub Actions и ручной тест на iPhone: калибровка по эталону на полу, измерение основания прямоугольного объекта в той же плоскости, ручной ввод центра/ориентации карты, проверка отображения и обхода планировщиком, отказ для наклонной/непрямоугольной поверхности, очистка объекта.
- Обработчики новых кнопок камеры сделаны необязательными для совместимости с существующими smoke-test окружениями, где эти элементы намеренно отсутствуют.

## 2026-11-30 — строгая проверка полноты параметрических сценариев

- Проверена актуальная `main`: HEAD `9975b1a43fe7bf59320d040838497537ad3b4fbd`; открытых PR не было.
- В `planner-worker.js` добавлена проверка, что плановое `scenarioCount` совпадает с `testedScenarioCount`, все завершённые записи содержат конечные значения параметров, статус сценарной чувствительности успешен и `kinematicParameterUncertaintyIncluded` явно равен true.
- При неполном/несогласованном доказательстве совместная проверка геометрии × исходной позы остаётся `not-evaluated`; плановое и завершённое количества сообщаются отдельно.
- В `tests/planner-worker.test.js` добавлена регрессия на несовпадающие planned/tested counts; корректные фикстуры обновлены под полный контракт.
- Worker URL обновлён до `20261130-21`, app bundle до `20261130-42`, Service Worker cache до `truckvision360-v276`; добавлены проверки PWA и ручной сценарий iPhone.
- `voice.js` не менялся.
- GitHub Actions на финальном SHA ветки ещё должны подтвердить тесты; до этого PR не объединять.
- Ограничение: это защита согласованности конечной выборки, не расширение математического покрытия и не гарантия безопасности реального автопоезда.

Следующий шаг: получить оба полных CI на PR, проверить статус joint replay в UI и продолжить аудит физических допусков седла/шкворня и трёхосной тележки.


## 2026-11-30 — повторная валидация содержимого параметрических сценариев

После объединения PR №93 проверен реальный контракт \`parameterSensitivity\` между \`articulated-planner.js\` и \`planner-worker.js\`. Найден дополнительный пробел: Worker проверял конечность значений и количество записей, но не требовал наличия каждого активного параметра в каждом endpoint-сценарии, не сверял значения с \`suppliedBounds\` и не проверял уникальность/покрытие endpoint-векторов.

В ветке \`fix/validate-parameter-scenario-coverage\` добавлена fail-closed валидация:
- активные параметры выводятся из \`suppliedBounds\` и сверяются с \`activeParameterCount\`;
- endpoint-сценарии должны содержать все активные ключи и соответствующие min/max;
- one-factor midpoint проверяется отдельно для каждого диапазона, midpoint которого отличается от nominal;
- для 1–3 параметров требуется полный endpoint-набор; для 4–31 — pairwise min/max покрытие каждой пары и совместный all-high endpoint;
- дубликаты, лишние/отсутствующие ключи, значения вне диапазона, неизвестные типы и неполное midpoint-покрытие блокируют joint replay.

PWA согласована до v277: \`truckvision.js?v=20261130-43\`, \`planner-worker.js?v=20261130-22\`, Service Worker \`truckvision360-v277\`. Добавлены регрессии на отсутствующий активный ключ, выход значения за границы, дублированный endpoint и положительную проверку четырёхпараметрического pairwise-набора.

\`voice.js\` не менялся. Проверка остаётся конечной сценарной выборкой, не непрерывной границей и не доказательством безопасности реального автопоезда. Полные CI и ручная проверка PWA ещё должны подтвердить итоговую ветку.


## 2026-11-30 — PWA v278: сверка доказательств с исходными диапазонами

При аудите PR #94 обнаружено, что Worker выводил `activeParameterCount` только из `parameterSensitivity`. Самосогласованный набор сценариев мог не включать один из диапазонов, фактически запрошенных в `options.vehicleParameterBounds`. Добавлена независимая сверка полного набора ключей, min/max и номинальных значений с `options.params`; число активных диапазонов теперь выводится также из исходного запроса. При пропуске, изменении диапазона или отсутствии доказательств joint replay остаётся `not-evaluated`.

Добавлены регрессионные сценарии для пропущенного диапазона, изменённых границ и отсутствующих метаданных. Worker URL обновлён до `planner-worker.js?v=20261130-23`, приложение — до `truckvision.js?v=20261130-44`, Service Worker cache — `truckvision360-v278`. `voice.js` не менялся. На момент записи полные GitHub Actions для нового HEAD ещё выполняются; объединение PR #94 отложено до их успешного завершения.

Ограничение: проверяется согласованность конечного набора endpoint/pairwise и однофакторных midpoint-сценариев с запрошенными диапазонами. Это не непрерывная worst-case граница и не доказательство безопасности реального автопоезда.

## 2026-11-30 — PWA v279: fail-closed wheel trajectory controls

При аудите диагностики трёхосной тележки найдено расхождение: `trailerAxleScrubExposure` уже отмечал отсутствие передачи/руля как неполные управляющие данные, но `trailerWheelTrajectoryDiagnostics` и `wheelTireTrajectoryDiagnostics` по умолчанию подставляли `gear=1` и `steer=0`. Это могло создавать интегральные оценки на выдуманном управлении.

В ветке `fix/explicit-control-metadata-wheel-diagnostics` изменены обе функции: групповая диагностика сохраняет выборочные центры, но блокирует интегрирование и классификацию внутренней стороны без необходимых полей; индивидуальная диагностика требует угол руля для ориентации передних покрышек и не подставляет передачу при интегрировании. Добавлены отрицательные тесты для отсутствующей передачи и отсутствующего руля.

PWA согласована до v279: `vehicle-physics.js?v=20261130-22` в HTML и Planner Worker, Service Worker cache `truckvision360-v279`. `voice.js` не менялся. PR #94 ранее объединён в main коммитом `3ea78e6c2f7207e542ffc6fd83b81cf7a2ffad83`. Полные CI для v279 ещё должны пройти на последнем SHA.

Ограничение: исправление устраняет фиктивные управляющие значения, но не добавляет модель переходных процессов КПП/рулевого управления, независимого руления осей, подвески или скольжения шин.

## 2026-11-30 — PWA v280: объяснение неполных управляющих данных

После изменения физической диагностики добавлено отображение причины в `truckvision.js`. Сводка трёх осей теперь отличает неизвестную внутреннюю сторону из-за отсутствующей передачи от прямого участка; причина отсутствия интегральной оценки показывает число сегментов с неполной передачей/рулём. Сводка индивидуальных покрышек отдельно сообщает об отсутствующей передаче или угле руля.

Обновлены HTML и Service Worker: `truckvision.js?v=20261130-45`, `vehicle-physics.js?v=20261130-22`, cache `truckvision360-v280`. Smoke-тесты проверяют согласованность версий и наличие новых сообщений. Физические и UI CI должны пройти на финальном SHA.

## 2026-11-30 — PWA v281: per-part clearance без фиктивных controls

После PR #95 выполнен аудит оставшихся мест, где отсутствие `gear` или `steer` превращалось в движение вперёд/прямо. В публичной функции `analyzeTrajectoryClearance` найден такой fallback: он мог влиять на оценку зазора по частям автопоезда и swept lower bound.

В новой ветке `fix-explicit-controls-per-part-clearance-v2` функция теперь отклоняет любой узел без явной передачи `+1/-1` и конечного угла руля. Snapshot и swept-rate расчёт используют только валидированные значения. Добавлены отрицательные тесты для отсутствующих полей в начальном и последующих узлах.

PWA согласована до v281: `articulated-planner.js?v=20261130-16` в HTML и Planner Worker, Service Worker cache `truckvision360-v281`; остальные ресурсы сохранены на версиях PR #95. `voice.js` не изменялся. Автоматические проверки новой ветки ещё ожидаются.

PR #95 объединён 2026-11-30 коммитом `67a1a33db0feca6a0450d3b1dd4d8c5622274ff8`. Финальные CI на head `6e9649e6977225429f5ad6ef82903c8bc30a2df1` прошли: Vehicle physics 647/647 и TruckVision checks 647/647.

Ограничение: проверка требует метаданные управляющих команд, но не измеряет фактическое положение селектора КПП или руля и не моделирует задержки/переходные процессы.


## 2026-11-30 — PWA v282: не объявлять неоднозначные малые повороты прямыми

При аудите `trailerWheelTrajectoryDiagnostics()` обнаружено, что сегмент с перемещением центра оси менее 1e-9 м **или** изменением курса менее 1e-8 рад безусловно классифицировался как `straight`. Для коротких/малых дуг это могло скрыть боковое смещение и давать вводящую в заблуждение подпись внутренней стороны.

В ветке `fix/density-independent-wheel-turn-classification` классификация уточнена: при заметном изменении курса сохраняется направление по знаку кратчайшего изменения курса; при малом изменении курса вычисляется боковая составляющая хорды относительно предыдущего курса полуприцепа. `straight` выдаётся только если боковое смещение не превышает `max(1e-9 м, 1e-8 × длина хорды)`. Если боковое смещение больше допуска, возвращается `undetermined`, а `innerSide/outerSide` остаются null. Сегмент без перемещения опорной точки и центра оси, без изменения курса, помечается `stationary`; изменение курса без перемещения опорной точки остаётся `undetermined`.

Добавлены регрессионные тесты на боковой micro-turn и неподвижный сегмент. UI сводка теперь различает прямые, неподвижные и геометрически неоднозначные сегменты. Документация и iPhone checklist обновлены.

PWA согласована до v282: `vehicle-physics.js?v=20261130-23`, `truckvision.js?v=20261130-46`, Planner Worker `planner-worker.js?v=20261130-24`, Service Worker cache `truckvision360-v282`. `voice.js` не менялся.

Ограничение: классификация остаётся по дискретным узлам и кратчайшей разности курса. Она не доказывает непрерывную кривизну между узлами; при редкой выборке дуга может остаться неразрешённой. Физическая модель трёх осей остаётся жёсткой кинематической моделью без независимого руления, подвески, контактных сил и скольжения шин. Автоматические CI и ручной Safari/iPhone тест для этой ветки должны подтвердить итог; физическое испытание реального автопоезда не проводилось.

## 2026-11-30 — PWA v283: не оценивать сложность манёвра без управляющих данных

База изменений: `main` после merge PR #97, commit `13ecee15595f60a7dc823836242f74969be3e49f`.

В `truckvision.js` добавлена чистая сводка `summarizeRouteControlMetadata()`, доступная тестам через `window.TruckVisionRouteControlMetadata`. Она проверяет передачу `+1/-1`, конечный рулевой угол и флаги `gearKnown/steerKnown` во всех сегментах движения (узлах после начального состояния). Ранее `routeMetrics()` молча подставляла передачу вперёд и нулевой руль для отсутствующих значений; теперь показатели переключений, заднего хода и общая оценка сложности публикуются только при полном подтверждении метаданных. При неполных данных уровень сложности — «Не определена», причина отображается оператору, оценка маршрута помечается неполной и виртуальный автопроезд блокируется.

Добавлены три теста: корректная сводка для маршрута вперёд/назад, отсутствие передачи и `gearKnown:false`, отсутствие/некорректность рулевого угла и `steerKnown:false`. PWA обновлена до v283: `truckvision.js?v=20261130-47`, Service Worker cache `truckvision360-v283`; Worker и физический модуль не менялись. Обновлены `PHYSICS-MODEL.md` и `IPHONE-TEST-CHECKLIST.md`.

Коммиты:
- `951b38deb82de201506f2bc81bd6300778db5201` — логика route control metadata и блокировка оценки при неполных данных.
- `eb7d38ed1da3f870817c981ec8b0318de0dd7990` — три регрессионных теста.
- `1da7f3b003f67081b66c8b69126b26ea7c69a5b1` — версия app script v283.
- `8981266609ea8b97b69f2a57cb3d4d515cf639fb` — Service Worker cache v283.
- `ad41e1dd13651fd2a1bd0310e8196f35132bc594` — проверки PWA v283 и отсутствия fallback.
- `5d703ad1b5e473f93688d1125d3b0668900d02e6` — документация физических ограничений.
- `14da8b7e63e59c5da27a9707819499a341f111c8` — чек-лист iPhone.

Полные GitHub Actions для этой ветки ещё не запускались на момент записи; PR будет создан после проверки согласованности файлов. Ручной iPhone Safari и физический автопоезд не испытаны. `voice.js` и `camera-measure.js` не изменялись.

Начальный узел может быть неизвестен до первой команды: его `gearKnown:false`/`steerKnown:false` не трактуется как отсутствие управляющих данных в движущемся сегменте. Для каждого последующего сегмента передача и рулевой угол должны быть явно заданы; первая команда при неизвестном начальном управлении описывается отдельно, без подстановки нулевого руля или передачи вперёд.

## 2026-11-30 — уточнение начального состояния и PWA v284

При проверке планировщика выяснено, что начальный узел маршрута намеренно может иметь `gearKnown:false` и `steerKnown:false`: это состояние до первой команды, а не движущийся сегмент. Проверка уточнена: обязательные явные `gear` и `steer` применяются ко всем узлам движения после начального. Если начальные значения известны, переход к первой команде учитывается; если неизвестны, первая передача не считается переключением, а первое рулевое действие оценивается по абсолютной команде. Это явно отражается в диагностическом объяснении и не выдаётся за измеренное изменение от фактического начального положения.

Исправлены три дублирования, появившиеся при автоматической замене блоков в `routeMetrics()`: повторная проверка препятствия, повторное объявление массива причин и повторное сообщение о калибровке геометрии. Добавлены утверждения теста о неизвестном начальном управлении.

PWA v284 заменяет промежуточную v283: `truckvision.js?v=20261130-48`, Service Worker cache `truckvision360-v284`. Worker остаётся `planner-worker.js?v=20261130-24`. Обновлён iPhone checklist.

Новые коммиты:
- `f1334e5a231c745dc84dbf73037056c7109ecfd6` — отделить начальное состояние от управляющих команд сегментов.
- `321d7b0aae76a8631584b921b16b9884c96772a0` — тесты начального неизвестного состояния.
- `63304554f69cdc6c45ed84260fbbe97ddb51603d` — уточнение документации.
- `6dca6c14120218eb21c04f62e100fb12ad2bc706` — явно сообщать неизвестную начальную базу.
- `a3e18e861435aa0f711d9c04eb2c0268f31a9cde` — убрать дублированные guards/declarations.
- `fd8bc930e15d3c5f8480e741d919ed296f85ee75` — объяснить неизвестное начальное управление.
- `8633737f738224f1d40b729c32b01fbc93f5cda9` — тестировать предупреждения о начальном состоянии.
- `7b52d10e921ca0966e3292042460dfe6963bfaf8` — app script v284.
- `c76008bce05c777adb733a846258a6399b5ce1cd` — Service Worker cache v284.
- `24b45212a5d20aca3a8e50f4b942c55241191beb` — smoke-тесты PWA v284.
- `0486a204f4fd97c1b9aefb2d25a9138d8d4713bd` — iPhone checklist v284.

Полные GitHub Actions для окончательного head ещё не запущены. После создания PR необходимо дождаться обоих полных CI; до этого изменения не объединять. Реальные iPhone Safari и физический автопоезд не испытаны. `voice.js` и `camera-measure.js` не менялись.

## 2026-11-30 — PWA v285: обновить cache-bust после исправления preview

После успешной публикации Preview на промежуточном head `9c2361d` был исправлен дублированный фрагмент строки route advice в `truckvision.js` (commit `698373e309c0fcb8ac04ebcae7e63a0dd634e4c4`). Поскольку Preview v284 уже был доступен, сохранение прежних URL могло оставить у повторно посещавшего Preview браузера старый файл в том же Service Worker cache. Поэтому обновлены app URL и cache name: `truckvision.js?v=20261130-49`, `truckvision360-v285`. Согласованы `index.html`, `sw.js`, PWA smoke test и iPhone checklist. Preview v284 был успешен; Preview v285 и полные CI для нового head ожидаются.


### PR #99 — контроль флагов gearKnown / steerKnown в диагностике колёс

Аудит выявил, что несколько функций использовали числовые значения gear и steer, даже когда соответствующий флаг явно сообщал, что значение неизвестно. В vehicle-physics.js устранены такие подстановки в диагностике осевой группы, трёх осей и отдельных покрышек; в articulated-planner.js per-wheel clearance теперь fail-closed для неподтверждённого руля в движущемся сегменте и для неизвестной передачи на движущемся сегменте. Неизвестная начальная передача не превращается в +1, а записывается как отдельный выбор первой передачи. Для неподтверждённого начального угла руля используется только ориентационно-независимая описанная оболочка неподвижной позы; первое известное рулевое воздействие проверяется отдельно.

Добавлены 6 регрессионных тестов. Ресурсы PWA обновлены до v287: физический модуль 20261130-24, приложение 20261130-50, cache truckvision360-v287, синхронизированы HTML, Planner Worker, Service Worker и smoke assertions. Это программная защита от stale metadata, а не датчик фактической передачи/руля и не гарантия безопасного зазора. CI и Preview v287 ожидают проверки.


Промежуточные полные CI #1867/#1459 на SHA cdfa2d2 выявили 6 регрессий (653/659): per-wheel clearance слишком строго отклонял неизвестный угол руля в неподвижной исходной позе, хотя существующая модель различает начальное состояние и первое рулевое действие. Исправление не доверяет stale steer: для исходной позы использует только ориентационно-независимую описанную оболочку вокруг центра шины, не оценивает ориентированный полигон, а первое известное рулевое воздействие проверяет отдельно до движения. Неизвестный steer в движущемся сегменте по-прежнему блокирует per-wheel clearance. Полные CI #1879/#1471 на SHA 5d3ca2a завершились с 658/659: единственная ошибка была в чрезмерно экранированном regex smoke-теста. Исправлено коммитом 3fa63193b08c796f3887645b11e444b677213c59; повторные CI на последнем SHA пока не подтверждены. После тестового исправления добавлен коммит статуса до SHA 3b7a21cbff3f650fbfdcb63b298951033099179c. Preview v287 не подтверждён.

### 2026-11-30 — PWA v288: explicit steering required by shared wheel geometry

- Removed the implicit `steer = 0` fallback from `vehicle-physics.js` `wheelFootprints()`. When the third argument is omitted, the state must carry a finite steering angle and must not declare `steerKnown: false`.
- Added a regression test for missing steering, stale numeric steering explicitly marked unknown, a confirmed state angle, and an explicit caller override.
- Updated the one axle-group fixture that intentionally used the old straight-ahead default.
- Aligned page, Planner Worker and Service Worker resources to physics v25, worker v25 and cache v288.
- `voice.js` and `camera-measure.js` remain unchanged.
- Full CI is required on the final PR head. No physical iPhone or vehicle test is claimed.

### 2026-11-30 — PWA v289: unknown steering uses a conservative collision envelope

PR #101 was rechecked against both required GitHub Actions runs on head fdb8b4aa3011064f788f6982188d934fa97e1562. Vehicle physics run #46503576721 and TruckVision checks run #46503576864 both completed successfully on that exact SHA. PR #101 was merged as 4a44d65fbf538f7f0b98429ce13b5f2e1a6b275d.

The next audit found two remaining implicit-zero paths: vehicleCollisionParts() defaulted a missing angle to 0, and createClearanceChecker() did the same before calling it. The new branch fix-collision-clearance-unknown-steering-v289 removes both assumptions.

- A static pose with unknown steering uses a 16-sided circumscribed envelope around each front-tire center. The neutral angle is used only to compute centers; no straight-ahead orientation is asserted.
- Collision groups report unknown-circumscribed-envelope, and the app warns that front-wheel orientation is not confirmed.
- createClearanceChecker() forwards an optional explicit override or lets the physics module resolve the state; it no longer inserts a zero fallback.
- analyzeTrajectoryClearance() allows an unknown initial stationary pose via the envelope, but rejects missing/stale gear or steering metadata on every moving state.
- Planner start clearance uses the unknown-pose envelope; candidate control-start clearance still uses the explicit candidate steering command.
- Perception-derived poses mark steering unknown. The simulator stores explicit model commands in simulated states; oriented wheel outlines are omitted while the current pose steering is unknown.
- Planned swept corridors and route-clearance summaries are withheld if a moving segment lacks confirmed controls.

PWA resources are aligned to v289: vehicle-physics v26, articulated-planner v17, truckvision v51, planner-worker v26, Service Worker cache truckvision360-v289. Added tests for the conservative envelope, stale steering flags, initial unknown pose, and moving-state rejection. Updated physics documentation and iPhone checklist. voice.js and camera-measure.js were not changed.

The new PR's full CI is pending. No Cloudflare Pages v289 publication, physical iPhone Safari test, vehicle calibration, or closed-course test is claimed.

### 2026-11-30 — PWA v290: do not invent controls in articulation peak snapshots

A follow-up audit found that articulationExposure() still labeled a peak at an unknown initial pose with gear +1 and steer 0, even though the planner's initial snapshot now preserves those controls as unknown. The peak report now uses stateGearKnown()/stateSteerKnown(), emits null for unknown gear/steer, and includes explicit known flags. The articulation angle remains available because it depends on tractor/trailer headings, not the transmission or steering input.

Added a regression test for an unknown initial pose and updated the expected known-state snapshot. PWA resources are aligned to articulated-planner v18, planner-worker v27, vehicle-physics v26, truckvision v51, and Service Worker cache v290. Full CI is required on the final PR head. No voice.js or camera-measure.js changes.

### PR #102 validation note — test fixtures corrected, final CI pending

The first PR #102 full test attempt exposed two test-only issues: the gate-envelope test's near-equal route candidates became intentionally ambiguous after the initial steering envelope reduced the nominal clearance slightly, and the explicit-steering override fixture omitted the required measured tractorSteeringTrack. The test now uses a tighter comparison tolerance so it isolates gate-envelope geometry, and the explicit override fixture supplies a test-only 2.05 m steering track. The initial articulation snapshot test was also corrected to use local known-flag checks rather than helpers scoped inside per-wheel analysis.

The latest head is e4d7d59892541c311c6b6d3a914ede0057d2f9ee. Cloudflare Pages Preview deployed successfully at https://2f81de39.truckvision360.pages.dev. Vehicle physics run #46518618653 and TruckVision checks run #46518618629 are still running; the Cloudflare Workers build check is also in progress. PR #102 remains draft/open until both full suites complete successfully.


### 2026-11-30 — PR #102 merged; PWA v291 route control metadata audit

PR #102 (`Use conservative collision geometry when steering is unknown`) was merged after both full GitHub Actions suites completed successfully on head `1e63d5271edfe990e7a4de1368e06fb1aea3a19a`: Vehicle physics run #1909 and TruckVision checks run #1501. Merge commit: `1b9b14c857032665bf6f2a3f50b3f541dcc519c9`. Cloudflare Pages Preview for the PR head was reported successful at https://2a7f7774.truckvision360.pages.dev. This was a Preview deployment, not a production release.

The next audit found remaining forward-gear assumptions in `nextGearTransitionBoundary()`, `scoreCandidateRoute()`, and virtual route playback. The v291 branch now returns an explicit invalid result for unknown current/future gear, refuses to score candidate routes when any moving state lacks confirmed gear or steering, and blocks recommendation if one of the four constrained first-action candidates has incomplete control metadata. Playback starts only after all moving states are validated, rechecks the active route node, and stops if gear metadata becomes unknown. Idle playback state stores `currentGear: null`.

Regression tests cover unknown current/future gear, stale `gearKnown:false`, unknown moving steering, valid candidate scoring, playback stop behavior, resume validation, and PWA resource alignment. PWA v291 uses `articulated-planner.js?v=20261130-19`, `truckvision.js?v=20261130-52`, `planner-worker.js?v=20261130-28`, and Service Worker cache `truckvision360-v291`.

The v291 branch is open for review. Full CI on the final head and Cloudflare Pages Preview are pending. `voice.js` and `camera-measure.js` are unchanged. No physical iPhone, actual Volvo FH, gearbox, or closed-course test is claimed.

### 2026-11-30 — PR #103: preserve unknown initial steering in route-search cost

A further audit of `plan()` found that the internal A* start node still seeded `steer: 0` even though the returned initial pose correctly marked steering unknown. That placeholder affected the heuristic by charging a steering-change penalty as if the wheel angle had been measured neutral. The initial search node now copies `gear` and `steer` from the validated initial snapshot, preserving unknown values as `null`; the change penalty is applied only when the previous angle is finite and known.

Added a deterministic regression test comparing unknown initial steering, a confirmed aligned angle, and a confirmed neutral angle. The test verifies the stale numeric angle is ignored and the neutral-to-turn penalty remains. PWA resources were bumped to v292: articulated planner v20, app v53, planner worker v29, Service Worker cache v292. This remains a heuristic cost correction, not a model of steering effort or vehicle dynamics. `voice.js` and `camera-measure.js` remain unchanged; full CI on the latest head is required before merge.

### 2026-11-30 — PR #103: preserve unknown controls in initial-pose replay

A further audit found `analyzeInitialPoseUncertainty()` was replacing the first route state's gear with `+1` and steering with `0` before replaying all 17 initial-pose scenarios. This bypassed the unknown-initial-control semantics used by the planner and per-wheel clearance checker. The replay now preserves initial gear/steering as `null` with explicit known flags, while continuing to require confirmed controls for every moving state. Scenario summaries expose initial-known flags, the orientation-independent front-tire envelope status, and initial gear/steering selection counts.

Added a regression test with stale initial numeric controls marked unknown and confirmed reverse/steering commands in moving states. PWA resources were bumped to v293: articulated planner v21, app v54, planner worker v30, Service Worker cache v293. This remains a 17-scenario fixed-control replay, not continuous uncertainty verification. `voice.js` and `camera-measure.js` remain unchanged; full CI on the latest head is required before merge.

### 2026-11-30 — PR #103 merged; PWA v293 and vehicle calibration protocol

PR #103 merged into `main` as `17f50e3abbdb5941b8485231c57f3e77ccd2e61d`. The final head `05b00f038cb40abbd506614cb1acce9fff3912eb` passed both full CI workflows: TruckVision checks #1520 and Vehicle physics #1928, each with 668/668 tests passing and zero failures; application syntax checks also passed. Cloudflare Pages Preview for v293 succeeded at https://54d8e4da.truckvision360.pages.dev. This is a Preview deployment; production deployment and physical iPhone Safari testing are not claimed.

The merge preserves unknown initial gear/steering through fixed-control pose-uncertainty replay, rejects missing controls in moving states, and avoids a fabricated zero-steering transition penalty in A* route cost. Added `VEHICLE-CALIBRATION-CHECKLIST.md` to document exact measurement points, positive uncertainty bounds, coplanar camera calibration, independent gate verification and closed-course acceptance. `voice.js` and `camera-measure.js` remain unchanged. Next blocker is actual measurements for the specific Volvo FH and tridem trailer.
