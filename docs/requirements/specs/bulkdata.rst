BulkData
========

.. req:: GET /{entity}/bulk-data
   :id: REQ_INTEROP_071
   :status: verified
   :tags: BulkData, SOVD

   The endpoint shall provide an overview of bulk-data categories supported by the addressed entity.

   Gateway supports all entity types: apps, components, areas, functions, and nested entities.
   Currently implemented category: ``rosbags``.

.. req:: GET /{entity}/bulk-data/{category}
   :id: REQ_INTEROP_072
   :status: verified
   :tags: BulkData, SOVD

   The endpoint shall list all bulk-data items available in the addressed bulk-data category on the entity.

   Returns BulkDataDescriptor array with id, name, mimetype, size, creation_date fields.
   For ``rosbags``, includes ``x-medkit`` extensions with fault_codes, duration_sec, format,
   recording_id, priority, the recording's retention priority, and deletable, true when every
   fault linked to the recording is CLEARED or HEALED.

.. req:: GET /{entity}/bulk-data/{category}/{bulk-data-id}
   :id: REQ_INTEROP_073
   :status: verified
   :tags: BulkData, SOVD

   The endpoint shall return the content of the addressed bulk-data item or its access information (e.g. download location).

   Returns binary file content with appropriate Content-Type (application/x-mcap or application/x-sqlite3)
   and Content-Disposition headers for browser download.

.. req:: POST /{entity}/bulk-data/{category}
   :id: REQ_INTEROP_074
   :status: verified
   :tags: BulkData, SOVD
   :links: REQ_INTEROP_071

   The endpoint shall upload new bulk data in the addressed category and create a
   corresponding bulk-data resource on the entity.

   Accepts multipart/form-data with a required ``file`` field and optional ``description``
   and ``metadata`` fields. Returns 201 Created with a Location header pointing to the new
   resource. Supported for components and apps. The ``rosbags`` category does not accept uploads.

.. req:: DELETE /{entity}/bulk-data/{category}/{bulk-data-id}
   :id: REQ_INTEROP_075
   :status: verified
   :tags: BulkData, SOVD
   :links: REQ_INTEROP_071

   The endpoint shall delete the addressed bulk-data item from the entity, if permitted.

   Returns 204 No Content on success. Supported for components and apps.
   In the ``rosbags`` category the item is one recording: every file of it, its directory and
   every row linking a fault to it go once every linked fault is CLEARED or HEALED (204), 409
   while a linked fault is active, 404 for an id that is not a recording in the entity's scope,
   503 when the fault manager cannot answer or holds the recording but cannot look up its directory.
