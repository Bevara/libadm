
#ifndef ADM_EXPORT_H
#define ADM_EXPORT_H

#ifdef ADM_STATIC_DEFINE
#  define ADM_EXPORT
#  define ADM_NO_EXPORT
#else
#  ifndef ADM_EXPORT
#    ifdef adm_EXPORTS
        /* We are building this library */
#      define ADM_EXPORT 
#    else
        /* We are using this library */
#      define ADM_EXPORT 
#    endif
#  endif

#  ifndef ADM_NO_EXPORT
#    define ADM_NO_EXPORT 
#  endif
#endif

#ifndef ADM_DEPRECATED
#  define ADM_DEPRECATED __attribute__ ((__deprecated__))
#endif

#ifndef ADM_DEPRECATED_EXPORT
#  define ADM_DEPRECATED_EXPORT ADM_EXPORT ADM_DEPRECATED
#endif

#ifndef ADM_DEPRECATED_NO_EXPORT
#  define ADM_DEPRECATED_NO_EXPORT ADM_NO_EXPORT ADM_DEPRECATED
#endif

#if 0 /* DEFINE_NO_DEPRECATED */
#  ifndef ADM_NO_DEPRECATED
#    define ADM_NO_DEPRECATED
#  endif
#endif

// use on an extern class template instantiation to force exporting of methods;
// not required on MSVC where exported methods of explicitly instantiated class
// templates are actually exported
#ifdef _MSC_VER
#define ADM_EXPORT_TEMPLATE_METHODS
#else
#define ADM_EXPORT_TEMPLATE_METHODS ADM_EXPORT
#endif

#endif /* ADM_EXPORT_H */
