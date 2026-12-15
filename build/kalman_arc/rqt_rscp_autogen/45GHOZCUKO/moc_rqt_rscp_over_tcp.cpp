/****************************************************************************
** Meta object code from reading C++ file 'rqt_rscp_over_tcp.hpp'
**
** Created by: The Qt Meta Object Compiler version 67 (Qt 5.15.3)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include <memory>
#include "../../../../kalman_arc/include/kalman_arc/rqt_rscp_over_tcp.hpp"
#include <QtCore/qbytearray.h>
#include <QtCore/qmetatype.h>
#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'rqt_rscp_over_tcp.hpp' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 67
#error "This file was generated using the moc from 5.15.3. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

QT_BEGIN_MOC_NAMESPACE
QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
struct qt_meta_stringdata_kalman_arc__RqtRscpOverTcp_t {
    QByteArrayData data[8];
    char stringdata0[126];
};
#define QT_MOC_LITERAL(idx, ofs, len) \
    Q_STATIC_BYTE_ARRAY_DATA_HEADER_INITIALIZER_WITH_OFFSET(len, \
    qptrdiff(offsetof(qt_meta_stringdata_kalman_arc__RqtRscpOverTcp_t, stringdata0) + ofs \
        - idx * sizeof(QByteArrayData)) \
    )
static const qt_meta_stringdata_kalman_arc__RqtRscpOverTcp_t qt_meta_stringdata_kalman_arc__RqtRscpOverTcp = {
    {
QT_MOC_LITERAL(0, 0, 26), // "kalman_arc::RqtRscpOverTcp"
QT_MOC_LITERAL(1, 27, 21), // "update_visible_fields"
QT_MOC_LITERAL(2, 49, 0), // ""
QT_MOC_LITERAL(3, 50, 17), // "update_stage_name"
QT_MOC_LITERAL(4, 68, 5), // "stage"
QT_MOC_LITERAL(5, 74, 15), // "publish_request"
QT_MOC_LITERAL(6, 90, 13), // "reconnect_tcp"
QT_MOC_LITERAL(7, 104, 21) // "update_response_label"

    },
    "kalman_arc::RqtRscpOverTcp\0"
    "update_visible_fields\0\0update_stage_name\0"
    "stage\0publish_request\0reconnect_tcp\0"
    "update_response_label"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_kalman_arc__RqtRscpOverTcp[] = {

 // content:
       8,       // revision
       0,       // classname
       0,    0, // classinfo
       5,   14, // methods
       0,    0, // properties
       0,    0, // enums/sets
       0,    0, // constructors
       0,       // flags
       0,       // signalCount

 // slots: name, argc, parameters, tag, flags
       1,    0,   39,    2, 0x08 /* Private */,
       3,    1,   40,    2, 0x08 /* Private */,
       5,    0,   43,    2, 0x08 /* Private */,
       6,    0,   44,    2, 0x08 /* Private */,
       7,    0,   45,    2, 0x08 /* Private */,

 // slots: parameters
    QMetaType::Void,
    QMetaType::Void, QMetaType::Int,    4,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,

       0        // eod
};

void kalman_arc::RqtRscpOverTcp::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a)
{
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<RqtRscpOverTcp *>(_o);
        (void)_t;
        switch (_id) {
        case 0: _t->update_visible_fields(); break;
        case 1: _t->update_stage_name((*reinterpret_cast< int(*)>(_a[1]))); break;
        case 2: _t->publish_request(); break;
        case 3: _t->reconnect_tcp(); break;
        case 4: _t->update_response_label(); break;
        default: ;
        }
    }
}

QT_INIT_METAOBJECT const QMetaObject kalman_arc::RqtRscpOverTcp::staticMetaObject = { {
    QMetaObject::SuperData::link<rqt_gui_cpp::Plugin::staticMetaObject>(),
    qt_meta_stringdata_kalman_arc__RqtRscpOverTcp.data,
    qt_meta_data_kalman_arc__RqtRscpOverTcp,
    qt_static_metacall,
    nullptr,
    nullptr
} };


const QMetaObject *kalman_arc::RqtRscpOverTcp::metaObject() const
{
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *kalman_arc::RqtRscpOverTcp::qt_metacast(const char *_clname)
{
    if (!_clname) return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_kalman_arc__RqtRscpOverTcp.stringdata0))
        return static_cast<void*>(this);
    return rqt_gui_cpp::Plugin::qt_metacast(_clname);
}

int kalman_arc::RqtRscpOverTcp::qt_metacall(QMetaObject::Call _c, int _id, void **_a)
{
    _id = rqt_gui_cpp::Plugin::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 5)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 5;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 5)
            *reinterpret_cast<int*>(_a[0]) = -1;
        _id -= 5;
    }
    return _id;
}
QT_WARNING_POP
QT_END_MOC_NAMESPACE
